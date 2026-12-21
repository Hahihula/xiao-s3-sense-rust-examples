//! Just enough HTTP/1.1 for the web demos: the request line, query
//! parameters and response headers.
//!
//! No networking here, so it is unit-tested on a PC; the demos read the
//! request from a TCP socket and write the response back.

use core::fmt::Write;

/// The parts of a request line (`GET /api/led?on=1 HTTP/1.1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request<'a> {
    /// `GET`, `POST`, ...
    pub method: &'a str,
    /// The path without the query, e.g. `/api/led`.
    pub path: &'a str,
    /// The part after `?`, empty if there is none.
    pub query: &'a str,
}

/// Parses the request line at the start of `head` (the bytes received so
/// far). `None` if the line is incomplete or malformed.
#[must_use]
pub fn parse_request(head: &[u8]) -> Option<Request<'_>> {
    let end = head.windows(2).position(|w| w == b"\r\n")?;
    let line = core::str::from_utf8(&head[..end]).ok()?;
    let mut parts = line.split(' ');
    let method = parts.next().filter(|m| !m.is_empty())?;
    let target = parts.next()?;
    if !parts.next()?.starts_with("HTTP/1.") {
        return None;
    }
    let (path, query) = target.split_once('?').unwrap_or((target, ""));
    Some(Request {
        method,
        path,
        query,
    })
}

/// Whether `head` holds the complete request header (ends with a blank line).
#[must_use]
pub fn header_complete(head: &[u8]) -> bool {
    head.windows(4).any(|w| w == b"\r\n\r\n")
}

/// The value of `key` in a query string like `a=1&color=ff0000`.
#[must_use]
pub fn query_param<'a>(query: &'a str, key: &str) -> Option<&'a str> {
    query
        .split('&')
        .filter_map(|pair| pair.split_once('='))
        .find(|(k, _)| *k == key)
        .map(|(_, v)| v)
}

/// Writes formatted text into a byte buffer; fails when it is full.
struct Cursor<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl Write for Cursor<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = self.len + s.len();
        let dst = self.buf.get_mut(self.len..end).ok_or(core::fmt::Error)?;
        dst.copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}

/// Formats into `buf` and returns the written bytes, or `None` if `buf` is
/// too small.
pub fn format<'a>(buf: &'a mut [u8], args: core::fmt::Arguments<'_>) -> Option<&'a [u8]> {
    let mut cursor = Cursor { buf, len: 0 };
    cursor.write_fmt(args).ok()?;
    let len = cursor.len;
    Some(&buf[..len])
}

/// The header of a response with a `body_len`-byte body; the connection is
/// closed after it.
pub fn response_header<'a>(
    buf: &'a mut [u8],
    status: &str,
    content_type: &str,
    body_len: usize,
) -> Option<&'a [u8]> {
    format(
        buf,
        format_args!(
            "HTTP/1.1 {status}\r\nContent-Type: {content_type}\r\n\
             Content-Length: {body_len}\r\nCache-Control: no-store\r\n\
             Connection: close\r\n\r\n"
        ),
    )
}

/// The head of an HTTP response (client side).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ResponseHead {
    /// Status code, e.g. 200.
    pub status: u16,
    /// Bytes of the status line and headers, including the blank line.
    pub head_len: usize,
    /// `Content-Length`, if given.
    pub content_length: Option<usize>,
    /// `Transfer-Encoding: chunked`.
    pub chunked: bool,
}

/// Parses the status line and headers at the start of `data` (the bytes
/// received so far). `None` until the blank line after the headers has
/// arrived, or if the status line is malformed.
#[must_use]
pub fn parse_response_head(data: &[u8]) -> Option<ResponseHead> {
    let head_len = data.windows(4).position(|w| w == b"\r\n\r\n")? + 4;
    let head = core::str::from_utf8(&data[..head_len]).ok()?;
    let mut lines = head.split("\r\n");
    let mut status_line = lines.next()?.split(' ');
    if !status_line.next()?.starts_with("HTTP/1.") {
        return None;
    }
    let status = status_line.next()?.parse().ok()?;
    let mut content_length = None;
    let mut chunked = false;
    for line in lines {
        let Some((name, value)) = line.split_once(':') else {
            continue;
        };
        let value = value.trim();
        if name.eq_ignore_ascii_case("content-length") {
            content_length = value.parse().ok();
        } else if name.eq_ignore_ascii_case("transfer-encoding") {
            chunked = value.eq_ignore_ascii_case("chunked");
        }
    }
    Some(ResponseHead {
        status,
        head_len,
        content_length,
        chunked,
    })
}

/// Decodes a complete chunked body in place and returns its length, or
/// `None` if it is malformed or incomplete.
pub fn dechunk(body: &mut [u8]) -> Option<usize> {
    let mut read = 0;
    let mut write = 0;
    loop {
        let line_end = body[read..].windows(2).position(|w| w == b"\r\n")? + read;
        let size_text = core::str::from_utf8(&body[read..line_end]).ok()?;
        // Chunk extensions (";name=value") are allowed and ignored.
        let size_text = size_text.split(';').next()?.trim();
        let size = usize::from_str_radix(size_text, 16).ok()?;
        read = line_end + 2;
        if size == 0 {
            return Some(write);
        }
        let chunk_end = read.checked_add(size)?;
        if chunk_end + 2 > body.len() || &body[chunk_end..chunk_end + 2] != b"\r\n" {
            return None;
        }
        body.copy_within(read..chunk_end, write);
        write += size;
        read = chunk_end + 2;
    }
}

/// Separates the parts of an MJPEG stream.
pub const MJPEG_BOUNDARY: &str = "frame";

/// The header of an MJPEG stream (`multipart/x-mixed-replace`): browsers
/// show each part, a JPEG image, in place of the previous one. The parts
/// follow with [`mjpeg_part_header`]; the stream ends when the connection
/// closes.
pub fn mjpeg_header(buf: &mut [u8]) -> Option<&[u8]> {
    format(
        buf,
        format_args!(
            "HTTP/1.1 200 OK\r\n\
             Content-Type: multipart/x-mixed-replace; boundary={MJPEG_BOUNDARY}\r\n\
             Cache-Control: no-store\r\nConnection: close\r\n\r\n"
        ),
    )
}

/// The boundary and header before a `jpeg_len`-byte JPEG in an MJPEG stream.
/// The image is followed by `\r\n`.
pub fn mjpeg_part_header(buf: &mut [u8], jpeg_len: usize) -> Option<&[u8]> {
    format(
        buf,
        format_args!(
            "--{MJPEG_BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {jpeg_len}\r\n\r\n"
        ),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn response_heads() {
        let r = b"HTTP/1.1 200 OK\r\nServer: nginx\r\ncontent-length: 42\r\n\r\n{\"ok\":true}";
        let head = parse_response_head(r).unwrap();
        assert_eq!(head.status, 200);
        assert_eq!(head.content_length, Some(42));
        assert!(!head.chunked);
        assert_eq!(&r[head.head_len..], b"{\"ok\":true}");

        let r = b"HTTP/1.1 302 Found\r\nTransfer-Encoding: chunked\r\n\r\n";
        let head = parse_response_head(r).unwrap();
        assert_eq!(
            (head.status, head.content_length, head.chunked),
            (302, None, true)
        );

        assert_eq!(parse_response_head(b"HTTP/1.1 200 OK\r\nX: y\r\n"), None);
        assert_eq!(parse_response_head(b"SPDY 200 OK\r\n\r\n"), None);
    }

    #[test]
    fn chunked_bodies() {
        let mut body = *b"4\r\nWiki\r\n6;x=1\r\npedia \r\nE\r\nin \r\n\r\nchunks.\r\n0\r\n\r\n";
        let len = dechunk(&mut body).unwrap();
        assert_eq!(&body[..len], b"Wikipedia in \r\n\r\nchunks.");

        let mut incomplete = *b"4\r\nWi";
        assert_eq!(dechunk(&mut incomplete), None);
        let mut bad = *b"zz\r\n";
        assert_eq!(dechunk(&mut bad), None);
    }

    #[test]
    fn mjpeg() {
        let mut buf = [0u8; 160];
        let h = core::str::from_utf8(mjpeg_header(&mut buf).unwrap()).unwrap();
        assert!(h.contains("multipart/x-mixed-replace; boundary=frame\r\n"));
        assert!(h.ends_with("\r\n\r\n"));

        let mut buf = [0u8; 96];
        let p = core::str::from_utf8(mjpeg_part_header(&mut buf, 12345).unwrap()).unwrap();
        assert_eq!(
            p,
            "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 12345\r\n\r\n"
        );
    }

    #[test]
    fn request_line() {
        let req = parse_request(b"GET /api/led?color=ff8000 HTTP/1.1\r\nHost: x\r\n\r\n").unwrap();
        assert_eq!(req.method, "GET");
        assert_eq!(req.path, "/api/led");
        assert_eq!(req.query, "color=ff8000");

        let req = parse_request(b"GET / HTTP/1.0\r\n").unwrap();
        assert_eq!((req.path, req.query), ("/", ""));
    }

    #[test]
    fn bad_request_lines() {
        assert_eq!(parse_request(b"GET / HTTP/1.1"), None); // incomplete
        assert_eq!(parse_request(b"GET /\r\n"), None);
        assert_eq!(parse_request(b" / HTTP/1.1\r\n"), None);
        assert_eq!(parse_request(b"GET / SPDY/3\r\n"), None);
    }

    #[test]
    fn header_end() {
        assert!(!header_complete(b"GET / HTTP/1.1\r\nHost: x\r\n"));
        assert!(header_complete(b"GET / HTTP/1.1\r\nHost: x\r\n\r\n"));
    }

    #[test]
    fn query_params() {
        assert_eq!(query_param("color=ff0000", "color"), Some("ff0000"));
        assert_eq!(query_param("a=1&color=00ff00&b", "color"), Some("00ff00"));
        assert_eq!(query_param("a=1", "color"), None);
        assert_eq!(query_param("", "color"), None);
    }

    #[test]
    fn header() {
        let mut buf = [0u8; 160];
        let h = response_header(&mut buf, "200 OK", "text/html", 42).unwrap();
        let h = core::str::from_utf8(h).unwrap();
        assert!(h.starts_with("HTTP/1.1 200 OK\r\n"));
        assert!(h.contains("Content-Length: 42\r\n"));
        assert!(h.ends_with("\r\n\r\n"));

        let mut small = [0u8; 10];
        assert!(response_header(&mut small, "200 OK", "text/html", 42).is_none());
    }
}
