//! The parts of the Telegram Bot API that need no network: a minimal JSON
//! reader, the updates and commands the bot understands, and the request
//! bodies it sends. Unit-tested on a PC; `https` does the transport.
//!
//! API reference: <https://core.telegram.org/bots/api>.

use alloc::{
    string::{String, ToString},
    vec::Vec,
};
use core::fmt::Write;

/// Just enough JSON to pick values out of the API's answers.
///
/// Values are handled as raw text slices of the input: [`get`](json::get) finds a
/// member of an object, [`items`](json::items) walks an array, and [`as_string`](json::as_string) decodes
/// a string (escapes included). Nothing is validated beyond what finding a
/// value needs.
pub mod json {
    use alloc::string::String;
    use core::fmt::Write;

    fn skip_ws(b: &[u8], mut i: usize) -> usize {
        while i < b.len() && matches!(b[i], b' ' | b'\t' | b'\n' | b'\r') {
            i += 1;
        }
        i
    }

    /// End (exclusive) of the string that starts at `b[i] == '"'`.
    fn string_end(b: &[u8], mut i: usize) -> Option<usize> {
        i += 1;
        while i < b.len() {
            match b[i] {
                b'\\' => i += 2,
                b'"' => return Some(i + 1),
                _ => i += 1,
            }
        }
        None
    }

    /// End (exclusive) of the value that starts at `b[i]`.
    fn value_end(b: &[u8], i: usize) -> Option<usize> {
        match *b.get(i)? {
            b'"' => string_end(b, i),
            b'{' | b'[' => {
                let mut depth = 0usize;
                let mut j = i;
                while j < b.len() {
                    match b[j] {
                        b'"' => {
                            j = string_end(b, j)?;
                            continue;
                        }
                        b'{' | b'[' => depth += 1,
                        b'}' | b']' => {
                            depth -= 1;
                            if depth == 0 {
                                return Some(j + 1);
                            }
                        }
                        _ => {}
                    }
                    j += 1;
                }
                None
            }
            // Number, true, false, null.
            _ => {
                let mut j = i;
                while j < b.len()
                    && !matches!(b[j], b',' | b'}' | b']' | b' ' | b'\t' | b'\n' | b'\r')
                {
                    j += 1;
                }
                (j > i).then_some(j)
            }
        }
    }

    /// The raw value of member `key` of the object `obj`, e.g. `42`,
    /// `"text"` (with the quotes) or `{...}`.
    #[must_use]
    pub fn get<'a>(obj: &'a str, key: &str) -> Option<&'a str> {
        let b = obj.as_bytes();
        let mut i = skip_ws(b, 0);
        if *b.get(i)? != b'{' {
            return None;
        }
        i += 1;
        loop {
            i = skip_ws(b, i);
            if *b.get(i)? != b'"' {
                return None; // '}' (not found) or malformed
            }
            let key_end = string_end(b, i)?;
            let name = &obj[i + 1..key_end - 1];
            i = skip_ws(b, key_end);
            if *b.get(i)? != b':' {
                return None;
            }
            let start = skip_ws(b, i + 1);
            let end = value_end(b, start)?;
            if name == key {
                return Some(&obj[start..end]);
            }
            i = skip_ws(b, end);
            if *b.get(i)? != b',' {
                return None;
            }
            i += 1;
        }
    }

    /// The raw elements of the array `arr`.
    #[must_use]
    pub fn items(arr: &str) -> Items<'_> {
        let b = arr.as_bytes();
        let i = skip_ws(b, 0);
        Items {
            text: arr,
            pos: i + 1,
            done: b.get(i) != Some(&b'['),
        }
    }

    /// Iterator returned by [`items`].
    pub struct Items<'a> {
        text: &'a str,
        pos: usize,
        done: bool,
    }

    impl<'a> Iterator for Items<'a> {
        type Item = &'a str;

        fn next(&mut self) -> Option<&'a str> {
            if self.done {
                return None;
            }
            let b = self.text.as_bytes();
            let start = skip_ws(b, self.pos);
            let end = match b.get(start) {
                Some(b']') | None => None,
                Some(_) => value_end(b, start),
            };
            let Some(end) = end else {
                self.done = true;
                return None;
            };
            let next = skip_ws(b, end);
            if b.get(next) == Some(&b',') {
                self.pos = next + 1;
            } else {
                self.done = true;
            }
            Some(&self.text[start..end])
        }
    }

    fn hex4(chars: &mut core::str::Chars<'_>) -> Option<u32> {
        let mut value = 0;
        for _ in 0..4 {
            value = value * 16 + chars.next()?.to_digit(16)?;
        }
        Some(value)
    }

    /// Decodes a raw JSON string value (with its quotes).
    #[must_use]
    pub fn as_string(raw: &str) -> Option<String> {
        let inner = raw.strip_prefix('"')?.strip_suffix('"')?;
        let mut out = String::with_capacity(inner.len());
        let mut chars = inner.chars();
        while let Some(c) = chars.next() {
            if c != '\\' {
                out.push(c);
                continue;
            }
            match chars.next()? {
                '"' => out.push('"'),
                '\\' => out.push('\\'),
                '/' => out.push('/'),
                'b' => out.push('\u{8}'),
                'f' => out.push('\u{c}'),
                'n' => out.push('\n'),
                'r' => out.push('\r'),
                't' => out.push('\t'),
                'u' => {
                    let high = hex4(&mut chars)?;
                    let code = if (0xD800..0xDC00).contains(&high) {
                        // A surrogate pair (emoji and other non-BMP characters).
                        if chars.next()? != '\\' || chars.next()? != 'u' {
                            return None;
                        }
                        let low = hex4(&mut chars)?;
                        if !(0xDC00..0xE000).contains(&low) {
                            return None;
                        }
                        0x10000 + ((high - 0xD800) << 10) + (low - 0xDC00)
                    } else {
                        high
                    };
                    out.push(char::from_u32(code)?);
                }
                _ => return None,
            }
        }
        Some(out)
    }

    /// Appends `s` to `out` as the inside of a JSON string.
    pub fn escape_into(out: &mut String, s: &str) {
        for c in s.chars() {
            match c {
                '"' => out.push_str("\\\""),
                '\\' => out.push_str("\\\\"),
                '\n' => out.push_str("\\n"),
                '\r' => out.push_str("\\r"),
                '\t' => out.push_str("\\t"),
                c if u32::from(c) < 0x20 => {
                    let _ = write!(out, "\\u{:04x}", u32::from(c));
                }
                c => out.push(c),
            }
        }
    }
}

/// One entry of a `getUpdates` answer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Update {
    /// Confirm with `offset = update_id + 1` in the next `getUpdates`.
    pub update_id: i64,
    /// `None` for update types the bot doesn't handle.
    pub message: Option<Message>,
}

/// The parts of a message the bot uses.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Message {
    /// Where to answer; also identifies who may control the camera.
    pub chat_id: i64,
    /// Unix time the message was sent.
    pub date: u64,
    /// The text, if it is a text message.
    pub text: Option<String>,
    /// The sender's first name.
    pub from: Option<String>,
}

/// Parses a `getUpdates` answer. `None` if it isn't `"ok": true` or is
/// malformed.
#[must_use]
pub fn parse_updates(body: &str) -> Option<Vec<Update>> {
    if json::get(body, "ok")? != "true" {
        return None;
    }
    let mut updates = Vec::new();
    for item in json::items(json::get(body, "result")?) {
        updates.push(Update {
            update_id: json::get(item, "update_id")?.parse().ok()?,
            message: json::get(item, "message").and_then(parse_message),
        });
    }
    Some(updates)
}

fn parse_message(message: &str) -> Option<Message> {
    let chat = json::get(message, "chat")?;
    Some(Message {
        chat_id: json::get(chat, "id")?.parse().ok()?,
        date: json::get(message, "date")
            .and_then(|d| d.parse().ok())
            .unwrap_or(0),
        text: json::get(message, "text").and_then(json::as_string),
        from: json::get(message, "from")
            .and_then(|from| json::get(from, "first_name"))
            .and_then(json::as_string),
    })
}

/// `Ok` if an API answer says `"ok": true`, else its `description`.
///
/// # Errors
///
/// The error description from the API (or a placeholder if there is none).
pub fn check(body: &str) -> Result<(), String> {
    if json::get(body, "ok") == Some("true") {
        return Ok(());
    }
    Err(json::get(body, "description")
        .and_then(json::as_string)
        .unwrap_or_else(|| "no description".to_string()))
}

/// What a chat message asks the bot to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// `/start` or `/help`.
    Help,
    /// `/photo`: send a picture now.
    Photo,
    /// `/timelapse [seconds]`: a picture every n seconds (`0` = off,
    /// no number = the default).
    Timelapse(Option<u32>),
    /// `/motion [permille]`: a picture when motion is detected, optionally
    /// with a new sensitivity (changed area in ‰).
    Motion(Option<u16>),
    /// `/lowpower [permille]`: like `/motion`, with the radio off until
    /// something moves.
    LowPower(Option<u16>),
    /// `/stop`: time-lapse, motion and low-power mode off.
    Stop,
    /// `/status`
    Status,
    /// Any other command, or a command with an invalid argument.
    Unknown,
}

/// The command at the start of `text`, `None` if it isn't one (no `/`).
/// Accepts `/cmd@BotName`, as Telegram sends it in groups.
#[must_use]
pub fn parse_command(text: &str) -> Option<Command> {
    let rest = text.trim().strip_prefix('/')?;
    let (word, arg) = rest
        .split_once(char::is_whitespace)
        .map_or((rest, ""), |(w, a)| (w, a.trim()));
    let word = word.split('@').next().unwrap_or(word).to_ascii_lowercase();
    // `None` if there is no argument, `Some(None)` if it doesn't parse.
    fn number<T: core::str::FromStr>(arg: &str) -> Option<Option<T>> {
        if arg.is_empty() {
            Some(None)
        } else {
            arg.parse().ok().map(Some)
        }
    }
    Some(match word.as_str() {
        "start" | "help" => Command::Help,
        "photo" => Command::Photo,
        "timelapse" => number(arg).map_or(Command::Unknown, Command::Timelapse),
        "motion" => number(arg).map_or(Command::Unknown, Command::Motion),
        "lowpower" => number(arg).map_or(Command::Unknown, Command::LowPower),
        "stop" => Command::Stop,
        "status" => Command::Status,
        _ => Command::Unknown,
    })
}

/// The command menu Telegram shows, for `setMyCommands`.
pub const COMMANDS_JSON: &str = r#"{"commands":[
{"command":"photo","description":"Take a photo now"},
{"command":"timelapse","description":"A photo every n seconds: /timelapse 60, 0 = off"},
{"command":"motion","description":"A photo when something moves: /motion [sensitivity 1-1000]"},
{"command":"lowpower","description":"Motion photos with Wi-Fi off in between: /lowpower [sensitivity 1-1000]"},
{"command":"stop","description":"Time-lapse, motion and low-power mode off"},
{"command":"status","description":"Camera and connection status"},
{"command":"help","description":"What this bot can do"}]}"#;

/// The body of `sendMessage` (JSON).
#[must_use]
pub fn send_message_body(chat_id: i64, text: &str) -> String {
    let mut body = String::with_capacity(text.len() + 40);
    let _ = write!(body, "{{\"chat_id\":{chat_id},\"text\":\"");
    json::escape_into(&mut body, text);
    body.push_str("\"}");
    body
}

macro_rules! boundary {
    () => {
        "xiao-esp32s3-sense-5f3c9a1e"
    };
}

/// `Content-Type` of a `sendPhoto` upload.
pub const PHOTO_CONTENT_TYPE: &str = concat!("multipart/form-data; boundary=", boundary!());

/// What follows the JPEG in a `sendPhoto` upload.
pub const PHOTO_FORM_TAIL: &str = concat!("\r\n--", boundary!(), "--\r\n");

/// What precedes the JPEG in a `sendPhoto` upload: the chat, the caption
/// and the header of the file part. The body is this, the JPEG and
/// [`PHOTO_FORM_TAIL`].
#[must_use]
pub fn photo_form_head(chat_id: i64, caption: &str) -> String {
    let mut head = String::with_capacity(caption.len() + 300);
    let _ = write!(
        head,
        concat!(
            "--",
            boundary!(),
            "\r\nContent-Disposition: form-data; name=\"chat_id\"\r\n\r\n{}\r\n--",
            boundary!(),
            "\r\nContent-Disposition: form-data; name=\"caption\"\r\n\r\n{}\r\n--",
            boundary!(),
            "\r\nContent-Disposition: form-data; name=\"photo\"; filename=\"photo.jpg\"\r\n\
             Content-Type: image/jpeg\r\n\r\n"
        ),
        chat_id, caption
    );
    head
}

#[cfg(test)]
mod tests {
    use super::*;

    const UPDATES: &str = r#"{"ok":true,"result":[
        {"update_id":815623001,
         "message":{"message_id":7,"from":{"id":5551234,"is_bot":false,"first_name":"Ana ïs","language_code":"en"},
                    "chat":{"id":5551234,"first_name":"Ana","type":"private"},
                    "date":1796710000,"text":"/timelapse@MyExampleTelegramBot 30",
                    "entities":[{"offset":0,"length":10,"type":"bot_command"}]}},
        {"update_id":815623002,"edited_message":{"chat":{"id":1}}},
        {"update_id":815623003,
         "message":{"chat":{"id":-100200300,"type":"group"},"date":1796710005,
                    "text":"say \"hi\" 📷 {not json}","photo":[{"file_id":"x"}]}}
    ]}"#;

    #[test]
    fn updates() {
        let updates = parse_updates(UPDATES).unwrap();
        assert_eq!(updates.len(), 3);
        let m = updates[0].message.as_ref().unwrap();
        assert_eq!(updates[0].update_id, 815_623_001);
        assert_eq!(m.chat_id, 5_551_234);
        assert_eq!(m.date, 1_796_710_000);
        assert_eq!(m.from.as_deref(), Some("Ana ïs"));
        assert_eq!(
            parse_command(m.text.as_deref().unwrap()),
            Some(Command::Timelapse(Some(30)))
        );
        assert_eq!(updates[1].message, None);
        let m = updates[2].message.as_ref().unwrap();
        assert_eq!(m.chat_id, -100_200_300);
        assert_eq!(m.text.as_deref(), Some("say \"hi\" 📷 {not json}"));
        assert_eq!(m.from, None);

        assert_eq!(
            parse_updates(r#"{"ok":true,"result":[]}"#),
            Some(Vec::new())
        );
        assert_eq!(parse_updates(r#"{"ok":false,"error_code":409}"#), None);
        assert_eq!(
            parse_updates(r#"{"ok":true,"result":[{"update_id":1"#),
            None
        );
    }

    #[test]
    fn json_values() {
        let obj = r#" { "a" : [1, {"b": "}"}], "n": -12 , "t":true,"s":"x\\y\/z\n" } "#;
        assert_eq!(json::get(obj, "a"), Some(r#"[1, {"b": "}"}]"#));
        assert_eq!(json::get(obj, "n"), Some("-12"));
        assert_eq!(json::get(obj, "t"), Some("true"));
        assert_eq!(
            json::get(obj, "s").and_then(json::as_string).as_deref(),
            Some("x\\y/z\n")
        );
        assert_eq!(json::get(obj, "missing"), None);
        assert_eq!(json::get("[1]", "a"), None);
        let items: Vec<&str> = json::items(json::get(obj, "a").unwrap()).collect();
        assert_eq!(items, [r#"1"#, r#"{"b": "}"}"#]);
        assert_eq!(json::items("[]").count(), 0);
        assert_eq!(json::as_string(r#""\ud83d""#), None); // lone surrogate
    }

    #[test]
    fn errors() {
        assert_eq!(check(r#"{"ok":true,"result":{}}"#), Ok(()));
        assert_eq!(
            check(r#"{"ok":false,"error_code":400,"description":"Bad Request: chat not found"}"#),
            Err("Bad Request: chat not found".to_string())
        );
        assert!(check("<html>").is_err());
    }

    #[test]
    fn commands() {
        assert_eq!(parse_command("/start"), Some(Command::Help));
        assert_eq!(parse_command(" /PHOTO "), Some(Command::Photo));
        assert_eq!(parse_command("/timelapse"), Some(Command::Timelapse(None)));
        assert_eq!(
            parse_command("/timelapse 0"),
            Some(Command::Timelapse(Some(0)))
        );
        assert_eq!(parse_command("/timelapse soon"), Some(Command::Unknown));
        assert_eq!(
            parse_command("/motion   25"),
            Some(Command::Motion(Some(25)))
        );
        assert_eq!(parse_command("/lowpower"), Some(Command::LowPower(None)));
        assert_eq!(
            parse_command("/LowPower@SomeBot 30"),
            Some(Command::LowPower(Some(30)))
        );
        assert_eq!(parse_command("/lowpower on"), Some(Command::Unknown));
        assert_eq!(parse_command("/stop@SomeBot"), Some(Command::Stop));
        assert_eq!(parse_command("/status"), Some(Command::Status));
        assert_eq!(parse_command("/selfdestruct"), Some(Command::Unknown));
        assert_eq!(parse_command("hello"), None);
    }

    #[test]
    fn bodies() {
        assert_eq!(
            send_message_body(-5, "a \"b\"\n\u{1}"),
            r#"{"chat_id":-5,"text":"a \"b\"\n\u0001"}"#
        );
        let head = photo_form_head(42, "Motion: 3 ‰");
        assert!(head.starts_with("--xiao-esp32s3-sense-5f3c9a1e\r\n"));
        assert!(head.contains("name=\"chat_id\"\r\n\r\n42\r\n"));
        assert!(head.contains("name=\"caption\"\r\n\r\nMotion: 3 ‰\r\n"));
        assert!(head.ends_with("Content-Type: image/jpeg\r\n\r\n"));
        assert_eq!(PHOTO_FORM_TAIL, "\r\n--xiao-esp32s3-sense-5f3c9a1e--\r\n");
        assert!(PHOTO_CONTENT_TYPE.ends_with("boundary=xiao-esp32s3-sense-5f3c9a1e"));
        // The command menu is valid enough for our own reader.
        assert_eq!(
            json::items(json::get(COMMANDS_JSON, "commands").unwrap()).count(),
            7
        );
    }
}
