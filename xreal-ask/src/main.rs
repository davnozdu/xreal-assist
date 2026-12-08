use base64::Engine;
use flate2::write::ZlibEncoder;
use flate2::Compression;
use serde_json::{json, Value};
use std::env;
use std::fs;
use std::io::{self, BufRead, BufReader, Read, Write};
use std::time::Duration;

struct Config {
    provider: String, /* "ollama" | "deepseek" | "openai" */
    endpoint: String,
    api_key: String,
    model: String,
    system: String,
    think: bool,
    llm_stress: bool,
}

fn load_config(path: &str) -> Config {
    let mut cfg = Config {
        provider: "ollama".to_string(),
        endpoint: "https://ollama.com".to_string(),
        api_key: String::new(),
        model: "deepseek-v4.1-flash:1017".to_string(),
        system: "Ты голосовой ассистент в AR-очках. Отвечай кратко, по делу, на русском языке, без markdown, звёздочек, списков и спецсимволов — простым разговорным текстом на 1-3 предложения, готовым для озвучивания вслух.".to_string(),
        think: false,
        llm_stress: true,
    };
    if let Ok(text) = fs::read_to_string(path) {
        for line in text.lines() {
            let l = line.trim();
            if l.is_empty() || l.starts_with('#') {
                continue;
            }
            if let Some((k, v)) = l.split_once('=') {
                let k = k.trim();
                let v = v.trim().trim_matches('"').trim_matches('\'');
                match k {
                    "provider" => cfg.provider = v.to_ascii_lowercase(),
                    "endpoint" => cfg.endpoint = v.trim_end_matches('/').to_string(),
                    "api_key" => cfg.api_key = v.to_string(),
                    "model" => cfg.model = v.to_string(),
                    "system" => cfg.system = v.to_string(),
                    "think" => cfg.think = v == "1" || v.eq_ignore_ascii_case("true"),
                    "llm_stress" => cfg.llm_stress = !(v == "0" || v.eq_ignore_ascii_case("false")),
                    _ => {}
                }
            }
        }
    }
    if cfg.llm_stress && !cfg.system.contains("знак плюс") {
        cfg.system.push_str(" Обязательно ставь знак плюс + прямо перед ударной гласной в каждом русском слове (например: прив+ет, раб+отает, н+а стол+е) и всегда пиши букву ё вместо е, где нужно. Числа пиши словами с ударением.");
    }
    if cfg.provider == "deepseek" && (cfg.endpoint.is_empty() || cfg.endpoint == "https://ollama.com") {
        cfg.endpoint = "https://api.deepseek.com".to_string();
    }
    cfg
}

fn png_chunk(tag: &[u8; 4], data: &[u8], out: &mut Vec<u8>) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(tag);
    out.extend_from_slice(data);
    let mut h = crc32fast::Hasher::new();
    h.update(tag);
    h.update(data);
    out.extend_from_slice(&h.finalize().to_be_bytes());
}

/* Convert binary PPM (P6) to compact fast-compressed PNG in RAM; pass through JPEG/PNG as-is. */
fn load_image_for_api(path: &str) -> Result<Vec<u8>, String> {
    let bytes = fs::read(path).map_err(|e| format!("read {}: {}", path, e))?;
    if bytes.len() < 12 || &bytes[0..2] != b"P6" {
        return Ok(bytes);
    }
    let mut i = 2usize;
    let mut nums = [0u32; 3];
    for n in 0..3 {
        while i < bytes.len() {
            if bytes[i] == b'#' {
                while i < bytes.len() && bytes[i] != b'\n' { i += 1; }
            } else if bytes[i].is_ascii_whitespace() {
                i += 1;
            } else {
                break;
            }
        }
        let start = i;
        while i < bytes.len() && bytes[i].is_ascii_digit() { i += 1; }
        let s = std::str::from_utf8(&bytes[start..i]).map_err(|_| "bad ppm header")?;
        nums[n] = s.parse::<u32>().map_err(|_| "bad ppm dim")?;
    }
    if i < bytes.len() && bytes[i].is_ascii_whitespace() { i += 1; }
    let (mut w, mut h) = (nums[0] as usize, nums[1] as usize);
    let rgb = &bytes[i..];
    if rgb.len() < w * h * 3 {
        return Err("truncated ppm".to_string());
    }
    /* Downscale 2x if larger than 560px wide so PNG upload stays fast (~80-180 KB) */
    let scaled: Vec<u8>;
    let src_rgb: &[u8] = if w > 560 {
        let nw = w / 2;
        let nh = h / 2;
        let mut out = vec![0u8; nw * nh * 3];
        for y in 0..nh {
            for x in 0..nw {
                let s = ((y * 2) * w + (x * 2)) * 3;
                let d = (y * nw + x) * 3;
                out[d] = rgb[s];
                out[d + 1] = rgb[s + 1];
                out[d + 2] = rgb[s + 2];
            }
        }
        w = nw; h = nh;
        scaled = out;
        &scaled
    } else {
        rgb
    };

    let mut enc = ZlibEncoder::new(Vec::new(), Compression::fast());
    let stride = w * 3;
    let mut row_buf = vec![0u8; stride + 1];
    row_buf[0] = 1; /* Sub filter: improves compression on screenshots & photos */
    for y in 0..h {
        let src = &src_rgb[y * stride..(y + 1) * stride];
        row_buf[1] = src[0];
        row_buf[2] = src[1];
        row_buf[3] = src[2];
        for x in 3..stride {
            row_buf[1 + x] = src[x].wrapping_sub(src[x - 3]);
        }
        enc.write_all(&row_buf).map_err(|e| e.to_string())?;
    }
    let idat = enc.finish().map_err(|e| e.to_string())?;

    let mut png = Vec::with_capacity(idat.len() + 64);
    png.extend_from_slice(&[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]);
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&(w as u32).to_be_bytes());
    ihdr.extend_from_slice(&(h as u32).to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]); /* 8-bit RGB */
    png_chunk(b"IHDR", &ihdr, &mut png);
    png_chunk(b"IDAT", &idat, &mut png);
    png_chunk(b"IEND", &[], &mut png);
    Ok(png)
}

fn clean_for_tts(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut prev_space = false;
    for ch in s.chars() {
        let c = match ch {
            '*' | '#' | '`' | '_' | '~' | '[' | ']' | '<' | '>' => ' ',
            '\n' | '\r' | '\t' => ' ',
            _ => ch,
        };
        if c == ' ' {
            if !prev_space && !out.is_empty() {
                out.push(' ');
                prev_space = true;
            }
        } else {
            out.push(c);
            prev_space = false;
        }
    }
    out.trim().to_string()
}

fn main() {
    let mut config_path = "/usrdata/opt/var/assist.conf".to_string();
    let mut image_path: Option<String> = None;
    let mut history_path: Option<String> = None;
    let mut reset_history = false;
    let mut model_override: Option<String> = None;
    let mut prompt_parts: Vec<String> = Vec::new();

    for arg in env::args().skip(1) {
        if let Some(v) = arg.strip_prefix("--config=") {
            config_path = v.to_string();
        } else if let Some(v) = arg.strip_prefix("--image=") {
            image_path = Some(v.to_string());
        } else if let Some(v) = arg.strip_prefix("--history=") {
            history_path = Some(v.to_string());
        } else if arg == "--reset-history" {
            reset_history = true;
        } else if let Some(v) = arg.strip_prefix("--model=") {
            model_override = Some(v.to_string());
        } else if arg == "--diag" {
            let agent = ureq::Agent::config_builder()
                .ip_family(ureq::config::IpFamily::Ipv4Only)
                .timeout_global(Some(Duration::from_secs(15)))
                .http_status_as_error(false)
                .build()
                .new_agent();
            for u in ["https://1.1.1.1/", "https://ollama.com/api/tags"] {
                eprint!("[diag] GET {} -> ", u);
                match agent.get(u).call() {
                    Ok(mut r) => {
                        let st = r.status();
                        let body = r.body_mut().read_to_string().unwrap_or_default();
                        eprintln!("HTTP {} ({} bytes)", st, body.len());
                    }
                    Err(e) => eprintln!("ERR: {:?}", e),
                }
            }
            return;
        } else if arg == "-h" || arg == "--help" {
            eprintln!("Usage: xreal-ask [--config=PATH] [--image=IMG.ppm|png|jpg] [--model=NAME] [question...]");
            return;
        } else {
            prompt_parts.push(arg);
        }
    }

    let mut prompt = prompt_parts.join(" ");
    if prompt.trim().is_empty() {
        let mut s = String::new();
        let _ = io::stdin().read_to_string(&mut s);
        prompt = s.trim().to_string();
    }
    if prompt.is_empty() {
        prompt = "Опиши кратко, что здесь изображено.".to_string();
    }

    let mut cfg = load_config(&config_path);
    if let Some(m) = model_override {
        cfg.model = m;
    }
    if cfg.api_key.is_empty() && cfg.provider != "openai" && cfg.provider != "custom" {
        eprintln!("[xreal-ask] error: api_key is empty in {}", config_path);
        std::process::exit(2);
    }

    let mut b64_img: Option<(String, &'static str)> = None;
    if let Some(ref ipath) = image_path {
        match load_image_for_api(ipath) {
            Ok(bytes) => {
                let mime = if bytes.len() >= 2 && bytes[0] == 0xFF && bytes[1] == 0xD8 {
                    "image/jpeg"
                } else {
                    "image/png"
                };
                eprintln!("[xreal-ask] image {} -> {} KB ({})", ipath, bytes.len() / 1024, mime);
                let b64 = base64::engine::general_purpose::STANDARD.encode(&bytes);
                b64_img = Some((b64, mime));
            }
            Err(e) => {
                eprintln!("[xreal-ask] error reading image: {}", e);
                std::process::exit(3);
            }
        }
    }

    /* Load temporary dialog history from RAM (/tmp/xreal_assist_hist.json) if active */
    let mut hist: Vec<Value> = Vec::new();
    if let Some(ref hpath) = history_path {
        if reset_history {
            let _ = fs::remove_file(hpath);
        } else if let Ok(txt) = fs::read_to_string(hpath) {
            if let Ok(Value::Array(arr)) = serde_json::from_str::<Value>(&txt) {
                hist = arr;
            }
        }
    }

    let is_openai = cfg.provider == "openai" || cfg.provider == "deepseek" || cfg.provider == "custom";
    let (url, body) = if is_openai {
        let endpoint = if cfg.endpoint.ends_with("/chat/completions") {
            cfg.endpoint.clone()
        } else if cfg.endpoint.ends_with("/v1") {
            format!("{}/chat/completions", cfg.endpoint)
        } else {
            format!("{}/v1/chat/completions", cfg.endpoint)
        };
        let mut msgs: Vec<Value> = vec![json!({ "role": "system", "content": cfg.system })];
        for h in &hist { msgs.push(h.clone()); }
        let user_msg = if let Some((ref b64, mime)) = b64_img {
            json!({
                "role": "user",
                "content": [
                    { "type": "text", "text": prompt },
                    { "type": "image_url", "image_url": { "url": format!("data:{};base64,{}", mime, b64) } }
                ]
            })
        } else {
            json!({ "role": "user", "content": prompt })
        };
        msgs.push(user_msg);
        let b = json!({
            "model": cfg.model,
            "messages": msgs,
            "stream": true
        });
        (endpoint, b)
    } else {
        let mut msgs: Vec<Value> = vec![json!({ "role": "system", "content": cfg.system })];
        for h in &hist { msgs.push(h.clone()); }
        let mut user_msg = json!({ "role": "user", "content": prompt });
        if let Some((ref b64, _)) = b64_img {
            user_msg["images"] = json!([b64]);
        }
        msgs.push(user_msg);
        let b = json!({
            "model": cfg.model,
            "messages": msgs,
            "think": cfg.think,
            "stream": true
        });
        (format!("{}/api/chat", cfg.endpoint), b)
    };
    let body_str = body.to_string();

    let agent = ureq::Agent::config_builder()
        .ip_family(ureq::config::IpFamily::Ipv4Only)
        .timeout_global(Some(Duration::from_secs(45)))
        .http_status_as_error(false)
        .build()
        .new_agent();

    let mut resp = None;
    let mut last_err = String::new();
    for attempt in 0..2 {
        let mut req = agent
            .post(&url)
            .header("Content-Type", "application/json")
            .header("Accept-Encoding", "identity")
            .header("User-Agent", "curl/8.5.0");
        if !cfg.api_key.is_empty() {
            req = req.header("Authorization", &format!("Bearer {}", cfg.api_key));
        }
        match req.send(body_str.as_bytes()) {
            Ok(r) => { resp = Some(r); break; }
            Err(e) => {
                last_err = format!("{:?}", e);
                if attempt == 0 {
                    eprintln!("[xreal-ask] attempt 1 failed ({}), retrying...", last_err);
                    std::thread::sleep(Duration::from_millis(600));
                }
            }
        }
    }

    match resp {
        Some(r) => {
            let status = r.status();
            let reader = BufReader::new(r.into_body().into_reader());
            let mut full = String::new();
            let mut raw_err = String::new();
            for line in reader.lines() {
                match line {
                    Ok(l) => {
                        let lt = l.trim();
                        if lt.is_empty() { continue; }
                        /* Handle both OpenAI SSE ("data: {...}") and Ollama NDJSON ("{...}") */
                        let json_str = if let Some(rest) = lt.strip_prefix("data:") {
                            let rt = rest.trim();
                            if rt == "[DONE]" { break; }
                            rt
                        } else {
                            lt
                        };
                        if let Ok(v) = serde_json::from_str::<Value>(json_str) {
                            /* Ollama streaming / non-streaming */
                            if let Some(c) = v.get("message").and_then(|m| m.get("content")).and_then(|c| c.as_str()) {
                                full.push_str(c);
                            }
                            /* OpenAI / DeepSeek streaming delta or non-streaming message */
                            if let Some(ch0) = v.get("choices").and_then(|c| c.get(0)) {
                                if let Some(c) = ch0.get("delta").and_then(|d| d.get("content")).and_then(|c| c.as_str()) {
                                    full.push_str(c);
                                } else if let Some(c) = ch0.get("message").and_then(|m| m.get("content")).and_then(|c| c.as_str()) {
                                    full.push_str(c);
                                }
                            }
                            if v.get("done").and_then(|d| d.as_bool()) == Some(true) {
                                break;
                            }
                        } else if raw_err.len() < 200 {
                            raw_err.push_str(lt);
                        }
                    }
                    Err(e) => {
                        if !full.is_empty() { break; }
                        eprintln!("[xreal-ask] stream read error (HTTP {}): {:?}", status, e);
                        std::process::exit(4);
                    }
                }
            }
            let cleaned = clean_for_tts(&full);
            if cleaned.is_empty() {
                eprintln!("[xreal-ask] empty response (HTTP {}): {}", status, raw_err);
                std::process::exit(4);
            }
            /* Append text turn to RAM history (keep last 12 messages = 6 turns, no raw base64 bloat) */
            if let Some(ref hpath) = history_path {
                hist.push(json!({ "role": "user", "content": prompt }));
                hist.push(json!({ "role": "assistant", "content": cleaned }));
                if hist.len() > 12 {
                    let drop_n = hist.len() - 12;
                    hist.drain(0..drop_n);
                }
                let _ = fs::write(hpath, Value::Array(hist).to_string());
            }
            println!("{}", cleaned);
        }
        None => {
            eprintln!("[xreal-ask] http error: {}", last_err);
            std::process::exit(5);
        }
    }
}
