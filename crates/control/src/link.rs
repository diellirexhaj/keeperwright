//! Messages between the computer and the chip. Twelve bytes each, so one takes 0.13 ms at 921 600 baud.
//!
//! ```text
//! A5 | kind | number | place µm (i32) | sure µm (u16) | time left 0.1 ms (u16) | CRC-8
//! ```
//!
//! Low byte first. A frame with a wrong checksum is dropped, the next one is there in 5 ms.

pub const START: u8 = 0xa5;
pub const SIZE: usize = 12;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Go to this place.
    Aim = 1,
    /// Nothing to do, but the computer is alive.
    Alive = 2,
    Arm = 3,
    Reset = 4,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Message {
    pub kind: Kind,
    pub number: u8,
    /// Metres from the middle.
    pub place: f32,
    /// One standard deviation in metres.
    pub sigma: f32,
    /// Seconds until the ball is at the line.
    pub left: f32,
}

pub fn crc(data: &[u8]) -> u8 {
    data.iter().fold(0, |c, b| (0..8).fold(c ^ b, |c, _| if c & 0x80 != 0 { (c << 1) ^ 0x07 } else { c << 1 }))
}

impl Message {
    pub fn alive(number: u8) -> Self {
        Self { kind: Kind::Alive, number, place: 0.0, sigma: 0.0, left: 0.0 }
    }

    pub fn write(&self) -> [u8; SIZE] {
        let mut b = [0; SIZE];
        (b[0], b[1], b[2]) = (START, self.kind as u8, self.number);
        b[3..7].copy_from_slice(&((self.place * 1e6) as i32).to_le_bytes());
        b[7..9].copy_from_slice(&((self.sigma * 1e6) as u16).to_le_bytes());
        b[9..11].copy_from_slice(&((self.left * 1e4) as u16).to_le_bytes());
        b[11] = crc(&b[..11]);
        b
    }

    pub fn read(b: &[u8; SIZE]) -> Option<Self> {
        if b[0] != START || crc(&b[..11]) != b[11] {
            return None;
        }
        let kind = match b[1] {
            1 => Kind::Aim,
            2 => Kind::Alive,
            3 => Kind::Arm,
            4 => Kind::Reset,
            _ => return None,
        };
        Some(Self {
            kind,
            number: b[2],
            place: i32::from_le_bytes([b[3], b[4], b[5], b[6]]) as f32 * 1e-6,
            sigma: f32::from(u16::from_le_bytes([b[7], b[8]])) * 1e-6,
            left: f32::from(u16::from_le_bytes([b[9], b[10]])) * 1e-4,
        })
    }
}

/// Finds frames in a stream of bytes, also when it starts in the middle of one.
#[derive(Clone, Copy, Debug, Default)]
pub struct Reader {
    data: [u8; SIZE],
    n: usize,
}

impl Reader {
    pub fn push(&mut self, byte: u8) -> Option<Message> {
        self.data[self.n] = byte;
        self.n += 1;
        if self.data[0] != START {
            self.n = 0;
            return None;
        }
        if self.n < SIZE {
            return None;
        }
        if let Some(m) = Message::read(&self.data) {
            self.n = 0;
            return Some(m);
        }
        // Not a frame: go on at the next possible start in what is already here.
        let next = (1..SIZE).find(|i| self.data[*i] == START).unwrap_or(SIZE);
        self.data.copy_within(next.., 0);
        self.n = SIZE - next;
        None
    }
}

/// Place and speed in turns, as an ODrive answers to `f 0`: two numbers with a space between them.
pub fn reading(line: &str) -> Option<(f32, f32)> {
    let mut n = line.split_ascii_whitespace().map(str::parse::<f32>);
    let both = (n.next()?.ok()?, n.next()?.ok()?);
    (both.0.is_finite() && both.1.is_finite()).then_some(both)
}

#[cfg(test)]
mod tests {
    use super::*;

    const M: Message = Message { kind: Kind::Aim, number: 7, place: -0.2345, sigma: 0.004, left: 0.1234 };

    #[test]
    fn there_and_back() {
        let r = Message::read(&M.write()).unwrap();
        assert!((r.place - M.place).abs() < 2e-6 && (r.sigma - M.sigma).abs() < 2e-6 && (r.left - M.left).abs() < 2e-4);
        assert_eq!((r.kind, r.number), (M.kind, 7));
    }

    #[test]
    fn every_single_wrong_bit_is_noticed() {
        for bit in 0..SIZE * 8 {
            let mut b = M.write();
            b[bit / 8] ^= 1 << (bit % 8);
            assert_eq!(Message::read(&b), None, "bit {bit}");
        }
    }

    #[test]
    fn frames_are_found_in_noise() {
        let mut r = Reader::default();
        let mut found = 0;
        for k in 0..200u32 {
            for j in 0..k % 9 {
                found += u32::from(r.push(if j == 1 { START } else { (k * 31 + j * 7) as u8 }).is_some());
            }
            for b in M.write() {
                found += u32::from(r.push(b).is_some());
            }
        }
        // A start byte in the noise may cost a frame, but never the ones after it.
        assert!(found >= 180, "{found}");
    }

    #[test]
    fn answers_of_the_driver_are_read_or_refused() {
        assert_eq!(reading("1.25 -0.5\r"), Some((1.25, -0.5)));
        for bad in ["", "1.25", "1.25 x", "nan 0", "inf 1", "unknown command"] {
            assert_eq!(reading(bad), None, "{bad}");
        }
    }
}
