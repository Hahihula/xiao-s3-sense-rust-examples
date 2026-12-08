//! A tiny brightness map of a JPEG image, independent of the hardware.
//!
//! [`LumaMapper::luma_map`] decodes only the DC coefficient of each 8 x 8 luma block of a
//! baseline JPEG, which is the block's average brightness. The result is a
//! map with one byte per block (80 x 60 for a 640 x 480 frame), good enough
//! to compare frames for motion. The entropy-coded data still has to be
//! walked (the AC coefficients are Huffman-decoded and skipped), but there
//! is no inverse DCT, colour conversion or upsampling, so it is cheap.
//!
//! Supported: baseline (SOF0) and extended sequential (SOF1) Huffman JPEG
//! with 8-bit samples, one to three components, any sampling factors and
//! restart intervals. Progressive and arithmetic-coded images are rejected.

/// Why an image couldn't be decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Not a JPEG, or the data ends early or is inconsistent.
    Corrupt,
    /// A valid JPEG this decoder doesn't handle (progressive, arithmetic
    /// coding, 12-bit samples, more than three components).
    Unsupported,
    /// The output buffer is smaller than the map (`width * height` bytes).
    BufferTooSmall,
}

/// Size of a brightness map: one byte per 8 x 8 luma block, row by row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MapSize {
    /// Blocks per row.
    pub width: usize,
    /// Rows of blocks.
    pub height: usize,
}

impl MapSize {
    /// Bytes the map takes.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.width * self.height
    }

    /// Whether the map is empty.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// A canonical Huffman table, decoded bit by bit.
#[derive(Clone, Copy)]
struct Huffman {
    /// For each code length 1..=16: largest code (or -1), index of its first
    /// symbol, smallest code.
    max_code: [i32; 17],
    val_ptr: [i32; 17],
    min_code: [i32; 17],
    symbols: [u8; 256],
    /// Codes of up to [`FAST_BITS`] bits, indexed by the next bits:
    /// `length << 8 | symbol`, 0 for longer codes.
    fast: [u16; 1 << FAST_BITS],
    defined: bool,
}

/// Codes up to this long are decoded with one table lookup.
const FAST_BITS: u32 = 9;

impl Huffman {
    const EMPTY: Self = Self {
        max_code: [-1; 17],
        val_ptr: [0; 17],
        min_code: [0; 17],
        symbols: [0; 256],
        fast: [0; 1 << FAST_BITS],
        defined: false,
    };

    /// Rebuilds the table in place from the 16 code-length counts and the
    /// symbols (at most 256).
    fn build(&mut self, counts: &[u8], symbols: &[u8]) -> Result<(), Error> {
        *self = Self::EMPTY;
        self.symbols[..symbols.len()].copy_from_slice(symbols);
        let mut code = 0i32;
        let mut k = 0i32;
        for len in 1..=16 {
            let n = i32::from(counts[len - 1]);
            if n > 0 {
                self.val_ptr[len] = k;
                self.min_code[len] = code;
                code += n;
                k += n;
                self.max_code[len] = code - 1;
                if code > 1 << len {
                    return Err(Error::Corrupt); // more codes than fit the length
                }
                if len as u32 <= FAST_BITS {
                    // Every index that starts with one of these codes.
                    let shift = FAST_BITS - len as u32;
                    for c in self.min_code[len]..code {
                        let symbol = symbols
                            .get((self.val_ptr[len] + c - self.min_code[len]) as usize)
                            .copied()
                            .unwrap_or(0);
                        let first = (c as usize) << shift;
                        let entries = self
                            .fast
                            .get_mut(first..first + (1 << shift))
                            .ok_or(Error::Corrupt)?;
                        entries.fill(((len as u16) << 8) | u16::from(symbol));
                    }
                }
            }
            code <<= 1;
        }
        if k as usize != symbols.len() {
            return Err(Error::Corrupt);
        }
        self.defined = true;
        Ok(())
    }

    fn decode(&self, bits: &mut BitReader<'_>) -> Result<u8, Error> {
        // Short codes (nearly all of them) in one lookup.
        let entry = self.fast[bits.peek(FAST_BITS) as usize];
        if entry != 0 {
            bits.consume(u32::from(entry >> 8));
            return Ok(entry as u8);
        }
        let mut code = 0i32;
        for len in 1..=16 {
            code = (code << 1) | bits.bit() as i32;
            if code <= self.max_code[len] {
                let i = self.val_ptr[len] + code - self.min_code[len];
                return Ok(self.symbols[i as usize]);
            }
        }
        Err(Error::Corrupt)
    }
}

/// Reads the entropy-coded data bit by bit, removing the `FF 00` byte
/// stuffing. At a marker it returns zero bits until [`BitReader::restart`].
struct BitReader<'a> {
    data: &'a [u8],
    pos: usize,
    acc: u32,
    count: u32,
    /// A marker was reached; no more data before a restart.
    at_marker: bool,
    /// The data ended without a marker: the image is truncated.
    ran_out: bool,
    /// Zero bytes put into `acc` after the marker or the end of the data.
    phantom: u32,
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            pos: 0,
            acc: 0,
            count: 0,
            at_marker: false,
            ran_out: false,
            phantom: 0,
        }
    }

    fn fill(&mut self) {
        while self.count <= 24 {
            let mut byte = 0;
            if self.at_marker {
                self.phantom += 1;
            } else if self.pos >= self.data.len() {
                self.ran_out = true;
                self.phantom += 1;
            } else {
                byte = self.data[self.pos];
                if byte == 0xFF {
                    match self.data.get(self.pos + 1) {
                        Some(0x00) => self.pos += 2,
                        _ => {
                            // A marker (RSTn or EOI): stop here.
                            self.at_marker = true;
                            self.phantom += 1;
                            byte = 0;
                        }
                    }
                } else {
                    self.pos += 1;
                }
            }
            self.acc |= u32::from(byte) << (24 - self.count);
            self.count += 8;
        }
    }

    fn bit(&mut self) -> u32 {
        self.bits(1)
    }

    /// The next `n` (1..=16) bits, without using them.
    fn peek(&mut self, n: u32) -> u32 {
        if self.count < n {
            self.fill();
        }
        self.acc >> (32 - n)
    }

    /// Drops `n` bits that [`BitReader::peek`] returned.
    fn consume(&mut self, n: u32) {
        self.acc <<= n;
        self.count -= n;
    }

    /// Reads `n` (0..=16) bits.
    fn bits(&mut self, n: u32) -> u32 {
        if n == 0 {
            return 0;
        }
        if self.count < n {
            self.fill();
        }
        let value = self.acc >> (32 - n);
        self.acc <<= n;
        self.count -= n;
        value
    }

    /// Checks that the data of a segment (up to the next marker) was used
    /// up exactly: no bits read past the marker (the data was cut short) and
    /// at most the final byte's padding left over (data went missing, so the
    /// blocks ran out first). Either means a damaged image, which would
    /// otherwise decode to garbage without an error.
    fn check_segment_end(&self) -> Result<(), Error> {
        let phantom_bits = self.phantom * 8;
        if phantom_bits > self.count {
            return Err(Error::Corrupt); // read past the end
        }
        let mut unread_bits = self.count - phantom_bits;
        if !self.at_marker {
            // Bytes not yet loaded before the marker.
            let mut i = self.pos;
            while i < self.data.len() {
                if self.data[i] == 0xFF {
                    if self.data.get(i + 1) != Some(&0x00) {
                        break;
                    }
                    i += 1;
                }
                unread_bits += 8;
                i += 1;
            }
        }
        if unread_bits > 15 {
            return Err(Error::Corrupt); // data left over
        }
        Ok(())
    }

    /// Skips to just after the next RSTn marker and empties the bit buffer.
    fn restart(&mut self) -> Result<(), Error> {
        self.check_segment_end()?;
        self.acc = 0;
        self.count = 0;
        self.at_marker = false;
        self.phantom = 0;
        while self.pos + 1 < self.data.len() {
            if self.data[self.pos] == 0xFF && (0xD0..=0xD7).contains(&self.data[self.pos + 1]) {
                self.pos += 2;
                return Ok(());
            }
            self.pos += 1;
        }
        Err(Error::Corrupt)
    }
}

/// Reads `s` extra bits and extends them to a signed value (JPEG `EXTEND`).
fn receive_extend(bits: &mut BitReader<'_>, s: u8) -> i32 {
    if s == 0 {
        return 0;
    }
    let v = bits.bits(u32::from(s)) as i32;
    if v < (1 << (s - 1)) {
        v - (1 << s) + 1
    } else {
        v
    }
}

#[derive(Clone, Copy, Default)]
struct Component {
    id: u8,
    h: usize,
    v: usize,
    quant: usize,
    dc_table: usize,
    ac_table: usize,
}

fn be16(data: &[u8], i: usize) -> Result<usize, Error> {
    let b = data.get(i..i + 2).ok_or(Error::Corrupt)?;
    Ok(usize::from(u16::from_be_bytes([b[0], b[1]])))
}

/// Makes brightness maps. Holds the Huffman tables (about 11 KiB), so keep
/// one and reuse it rather than putting it on a small stack.
#[derive(Clone)]
pub struct LumaMapper {
    dc_tables: [Huffman; 4],
    ac_tables: [Huffman; 4],
}

impl Default for LumaMapper {
    fn default() -> Self {
        Self::new()
    }
}

impl LumaMapper {
    /// A mapper with empty tables.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            dc_tables: [Huffman::EMPTY; 4],
            ac_tables: [Huffman::EMPTY; 4],
        }
    }

    /// Decodes the luma DC coefficients of `jpeg` into `out`, one byte of
    /// average brightness (0-255) per 8 x 8 luma block, row by row, and
    /// returns the map's size. Partial blocks at the right and bottom edges
    /// count as blocks.
    ///
    /// # Errors
    ///
    /// See [`Error`].
    pub fn luma_map(&mut self, jpeg: &[u8], out: &mut [u8]) -> Result<MapSize, Error> {
        luma_map(jpeg, out, &mut self.dc_tables, &mut self.ac_tables)
    }
}

fn luma_map(
    jpeg: &[u8],
    out: &mut [u8],
    dc_tables: &mut [Huffman; 4],
    ac_tables: &mut [Huffman; 4],
) -> Result<MapSize, Error> {
    if jpeg.get(..2) != Some(&[0xFF, 0xD8]) {
        return Err(Error::Corrupt);
    }
    // Quantisation tables: only the DC entry is needed.
    let mut dc_quant = [0u16; 4];
    for table in dc_tables.iter_mut().chain(ac_tables.iter_mut()) {
        table.defined = false;
    }
    let mut components = [Component::default(); 3];
    let mut n_components = 0;
    let mut width = 0;
    let mut height = 0;
    let mut restart_interval = 0;

    let mut i = 2;
    loop {
        // Markers may be preceded by fill bytes (FF).
        if jpeg.get(i) != Some(&0xFF) {
            return Err(Error::Corrupt);
        }
        while jpeg.get(i + 1) == Some(&0xFF) {
            i += 1;
        }
        let marker = *jpeg.get(i + 1).ok_or(Error::Corrupt)?;
        let len = be16(jpeg, i + 2)?;
        let seg = jpeg.get(i + 4..i + 2 + len).ok_or(Error::Corrupt)?;
        match marker {
            0xC0 | 0xC1 => {
                // Precision, height, width, components.
                if seg.len() < 6 || seg[0] != 8 {
                    return Err(Error::Unsupported);
                }
                height = be16(seg, 1)?;
                width = be16(seg, 3)?;
                n_components = usize::from(seg[5]);
                if n_components == 0 || n_components > 3 || width == 0 || height == 0 {
                    return Err(Error::Unsupported);
                }
                for (c, comp) in components.iter_mut().take(n_components).enumerate() {
                    let d = seg.get(6 + 3 * c..9 + 3 * c).ok_or(Error::Corrupt)?;
                    comp.id = d[0];
                    comp.h = usize::from(d[1] >> 4);
                    comp.v = usize::from(d[1] & 0x0F);
                    comp.quant = usize::from(d[2] & 3);
                    if comp.h == 0 || comp.v == 0 || comp.h > 4 || comp.v > 4 {
                        return Err(Error::Corrupt);
                    }
                }
            }
            0xC2 | 0xC3 | 0xC5..=0xC7 | 0xC9..=0xCB | 0xCD..=0xCF => {
                return Err(Error::Unsupported);
            }
            0xC4 => {
                // One or more Huffman tables.
                let mut p = 0;
                while p < seg.len() {
                    let class = seg[p] >> 4;
                    let id = usize::from(seg[p] & 3);
                    let counts = seg.get(p + 1..p + 17).ok_or(Error::Corrupt)?;
                    let n: usize = counts.iter().map(|&c| usize::from(c)).sum();
                    if n > 256 {
                        return Err(Error::Corrupt);
                    }
                    let symbols = seg.get(p + 17..p + 17 + n).ok_or(Error::Corrupt)?;
                    let table = if class == 0 {
                        &mut dc_tables[id]
                    } else {
                        &mut ac_tables[id]
                    };
                    table.build(counts, symbols)?;
                    p += 17 + n;
                }
            }
            0xDB => {
                // One or more quantisation tables; the DC entry comes first.
                let mut p = 0;
                while p < seg.len() {
                    let precision16 = seg[p] >> 4 != 0;
                    let id = usize::from(seg[p] & 3);
                    dc_quant[id] = if precision16 {
                        be16(seg, p + 1)? as u16
                    } else {
                        u16::from(*seg.get(p + 1).ok_or(Error::Corrupt)?)
                    };
                    p += 1 + if precision16 { 128 } else { 64 };
                }
            }
            0xDD => restart_interval = be16(seg, 0)?,
            0xDA => {
                // Start of scan: assign tables to components, then decode.
                let n = usize::from(*seg.first().ok_or(Error::Corrupt)?);
                if n != n_components {
                    // A non-interleaved (progressive-style) scan.
                    return Err(Error::Unsupported);
                }
                for s in 0..n {
                    let d = seg.get(1 + 2 * s..3 + 2 * s).ok_or(Error::Corrupt)?;
                    let comp = components[..n_components]
                        .iter_mut()
                        .find(|c| c.id == d[0])
                        .ok_or(Error::Corrupt)?;
                    comp.dc_table = usize::from(d[1] >> 4) & 3;
                    comp.ac_table = usize::from(d[1] & 0x0F) & 3;
                }
                let scan = ScanInfo {
                    components: &components[..n_components],
                    dc_tables,
                    ac_tables,
                    dc_quant: dc_quant[components[0].quant],
                    width,
                    height,
                    restart_interval,
                };
                return decode_scan(&jpeg[i + 2 + len..], &scan, out);
            }
            0xD9 => return Err(Error::Corrupt), // EOI before any scan
            _ => {}                             // APPn, COM, ...: skip
        }
        i += 2 + len;
    }
}

struct ScanInfo<'a> {
    components: &'a [Component],
    dc_tables: &'a [Huffman; 4],
    ac_tables: &'a [Huffman; 4],
    dc_quant: u16,
    width: usize,
    height: usize,
    restart_interval: usize,
}

fn decode_scan(data: &[u8], scan: &ScanInfo<'_>, out: &mut [u8]) -> Result<MapSize, Error> {
    let comps = scan.components;
    let h_max = comps.iter().map(|c| c.h).max().unwrap_or(1);
    let v_max = comps.iter().map(|c| c.v).max().unwrap_or(1);
    // A single-component image isn't interleaved: one block per MCU.
    let (luma_h, luma_v, mcu_w, mcu_h) = if comps.len() == 1 {
        (1, 1, 8, 8)
    } else {
        (comps[0].h, comps[0].v, 8 * h_max, 8 * v_max)
    };
    let mcus_x = scan.width.div_ceil(mcu_w);
    let mcus_y = scan.height.div_ceil(mcu_h);
    let size = MapSize {
        width: mcus_x * luma_h,
        height: mcus_y * luma_v,
    };
    // Luma is sampled at full resolution, so a luma block covers 8 x 8
    // pixels. Blocks past the image edge (padding of the last MCU) are
    // decoded but not stored, so the map covers the image only.
    let map = MapSize {
        width: scan.width.div_ceil(8).min(size.width),
        height: scan.height.div_ceil(8).min(size.height),
    };
    if out.len() < map.len() {
        return Err(Error::BufferTooSmall);
    }
    for c in comps {
        if !scan.dc_tables[c.dc_table].defined || !scan.ac_tables[c.ac_table].defined {
            return Err(Error::Corrupt);
        }
    }

    let mut bits = BitReader::new(data);
    let mut pred = [0i32; 3];
    let q = i32::from(scan.dc_quant.max(1));
    let total = mcus_x * mcus_y;
    for mcu in 0..total {
        if scan.restart_interval > 0 && mcu > 0 && mcu % scan.restart_interval == 0 {
            bits.restart()?;
            pred = [0; 3];
        }
        let (mx, my) = (mcu % mcus_x, mcu / mcus_x);
        for (ci, c) in comps.iter().enumerate() {
            let (bh, bv) = if comps.len() == 1 { (1, 1) } else { (c.h, c.v) };
            let dc_table = &scan.dc_tables[c.dc_table];
            let ac_table = &scan.ac_tables[c.ac_table];
            for by in 0..bv {
                for bx in 0..bh {
                    let s = dc_table.decode(&mut bits)?;
                    if s > 11 {
                        return Err(Error::Corrupt);
                    }
                    pred[ci] += receive_extend(&mut bits, s);
                    skip_ac(&mut bits, ac_table)?;
                    if ci == 0 {
                        let x = mx * luma_h + bx;
                        let y = my * luma_v + by;
                        if x < map.width && y < map.height {
                            // DC = 8 x (mean - 128) / quantiser.
                            let mean = 128 + pred[0] * q / 8;
                            out[y * map.width + x] = mean.clamp(0, 255) as u8;
                        }
                    }
                }
            }
        }
    }
    if bits.ran_out {
        return Err(Error::Corrupt);
    }
    bits.check_segment_end()?;
    Ok(map)
}

/// Decodes and discards the 63 AC coefficients of a block.
fn skip_ac(bits: &mut BitReader<'_>, table: &Huffman) -> Result<(), Error> {
    let mut k = 1;
    while k < 64 {
        let rs = table.decode(bits)?;
        let (r, s) = (rs >> 4, rs & 0x0F);
        if s == 0 {
            if r != 15 {
                return Ok(()); // end of block
            }
            k += 16;
        } else {
            k += usize::from(r);
            bits.bits(u32::from(s));
            k += 1;
        }
    }
    if k > 64 {
        return Err(Error::Corrupt);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The test images are 64 x 48 with flat 8 x 8 blocks:
    /// value `16 + 28 * bx + 4 * by`, colour `(v, v, (v + 100) % 256)`.
    fn expected_luma(bx: usize, by: usize, color: bool) -> i32 {
        let v = (16 + 28 * bx + 4 * by) as f64;
        if !color {
            return v as i32;
        }
        let b = (v + 100.0) % 256.0;
        (0.299 * v + 0.587 * v + 0.114 * b).round() as i32
    }

    fn check(jpeg: &[u8], color: bool) {
        let mut map = [0u8; 48];
        let size = LumaMapper::new().luma_map(jpeg, &mut map).unwrap();
        assert_eq!(
            size,
            MapSize {
                width: 8,
                height: 6
            }
        );
        for by in 0..6 {
            for bx in 0..8 {
                let got = i32::from(map[by * 8 + bx]);
                let want = expected_luma(bx, by, color);
                assert!(
                    (got - want).abs() <= 3,
                    "block ({bx}, {by}): got {got}, want {want}"
                );
            }
        }
    }

    #[test]
    fn color_420() {
        check(include_bytes!("../testdata/blocks_420.jpg"), true);
    }

    #[test]
    fn color_422_with_restart_markers() {
        // Sampled like the OV3660 (2x1), a restart marker after every MCU.
        check(include_bytes!("../testdata/blocks_422_rst.jpg"), true);
    }

    #[test]
    fn textured_image_matches_a_full_decoder() {
        // 160 x 120, a sine pattern plus noise (many AC coefficients), 4:2:2.
        // The reference holds the block averages of the luma decoded by
        // Pillow (libjpeg).
        let jpeg = include_bytes!("../testdata/texture_422.jpg");
        let reference = include_bytes!("../testdata/texture_422.luma");
        let mut map = [0u8; 300];
        let size = LumaMapper::new().luma_map(jpeg, &mut map).unwrap();
        assert_eq!(
            size,
            MapSize {
                width: 20,
                height: 15
            }
        );
        for (i, (&got, &want)) in map.iter().zip(reference).enumerate() {
            assert!(
                (i32::from(got) - i32::from(want)).abs() <= 2,
                "block {i}: got {got}, want {want}"
            );
        }
    }

    #[test]
    fn grayscale() {
        check(include_bytes!("../testdata/blocks_gray.jpg"), false);
    }

    #[test]
    fn rejects_progressive_and_garbage() {
        let mut map = [0u8; 48];
        assert_eq!(
            LumaMapper::new().luma_map(include_bytes!("../testdata/progressive.jpg"), &mut map),
            Err(Error::Unsupported)
        );
        assert_eq!(
            LumaMapper::new().luma_map(&[0x12, 0x34], &mut map),
            Err(Error::Corrupt)
        );
        let jpeg = include_bytes!("../testdata/blocks_420.jpg");
        assert_eq!(
            LumaMapper::new().luma_map(&jpeg[..200], &mut map),
            Err(Error::Corrupt)
        );
        // Cut inside the entropy-coded data.
        assert_eq!(
            LumaMapper::new().luma_map(&jpeg[..jpeg.len() - 100], &mut map),
            Err(Error::Corrupt)
        );
    }

    /// The textured image with `cut` bytes removed at `at` (inside the
    /// entropy-coded data), still ending in EOI: what a stream that lost
    /// data delivers.
    fn damaged(at: usize, cut: usize) -> std::vec::Vec<u8> {
        let jpeg = include_bytes!("../testdata/texture_422.jpg");
        let mut v = jpeg[..at].to_vec();
        v.extend_from_slice(&jpeg[at + cut..]);
        v
    }

    #[test]
    fn damaged_images_are_rejected() {
        let jpeg = include_bytes!("../testdata/texture_422.jpg");
        let mut map = [0u8; 300];
        let mut mapper = LumaMapper::new();
        // Data missing in the middle, at many places. Small cuts (a few
        // bytes) often go unnoticed: Huffman codes resynchronise, and only a
        // few blocks are wrong. Lost DMA chunks are larger.
        let start = jpeg.len() / 2;
        for at in (start..jpeg.len() - 300).step_by(97) {
            for cut in [100, 250, 1000, 4000] {
                // Keep the end (EOI) in place.
                let cut = cut.min(jpeg.len() - at - 2);
                assert!(
                    mapper.luma_map(&damaged(at, cut), &mut map).is_err(),
                    "{cut} bytes cut at {at}"
                );
            }
        }
        // Cut short just before EOI.
        let mut short = jpeg[..jpeg.len() - 40].to_vec();
        short.extend_from_slice(&[0xFF, 0xD9]);
        assert_eq!(mapper.luma_map(&short, &mut map), Err(Error::Corrupt));
    }

    #[test]
    fn small_buffer() {
        let mut map = [0u8; 47];
        assert_eq!(
            LumaMapper::new().luma_map(include_bytes!("../testdata/blocks_420.jpg"), &mut map),
            Err(Error::BufferTooSmall)
        );
    }
}
