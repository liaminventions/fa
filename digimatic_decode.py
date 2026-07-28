"""
Decoder for Mitutoyo Digimatic SPC frames when the USB adapter is
streaming the raw REQ/DATA/CK bitstream as ASCII '0'/'1' text

Frame layout (52 bits = 13 nibbles), each nibble transmitted LSB-first:

  d1-d4   : sync header, always 1111
  d5      : sign     (0 = +, 8 = -)
  d6-d11  : 6 measurement digits, MSD -> LSD
  d12     : decimal point position (2,3,4,5 -> digits after the point)
  d13     : unit (0 = mm, 1 = inch)
"""

import re
import serial  # pip install pyserial

DP_MAP = {0b0100: 2, 0b1100: 3, 0b0010: 4, 0b1010: 5}  # already-reversed codes -> decimal digits
UNIT_MAP = {0b0000: "mm", 0b1000: "in"}

def reverse_nibble(bits4: str) -> int:
    """Reverse bit order of a 4-char '0'/'1' string and return its integer value."""
    return int(bits4[::-1], 2)

def decode_frame(bitstring: str):
    """
    bitstring: a string of '0'/'1' chars containing (at least) one full
    52-bit frame, possibly with idle padding before/after.
    Returns dict with sign, value (float, mm), raw digits, unit.
    """
    # locate the sync header: four consecutive '1111' nibbles
    m = re.search(r'(1111){4}', bitstring)
    if not m:
        raise ValueError("no sync header (d1-d4 = 1111 x4) found in this line")

    start = m.start()
    frame = bitstring[start:start + 52]
    if len(frame) < 52:
        raise ValueError("not enough bits after sync header for a full frame")

    nibbles = [frame[i:i+4] for i in range(0, 52, 4)]  # 13 nibbles: d1..d13

    sign_nibble   = reverse_nibble(nibbles[4])          # d5
    digit_nibbles = [reverse_nibble(n) for n in nibbles[5:11]]  # d6-d11
    dp_raw        = nibbles[11]                          # d12 (already the "reversed" code in the table)
    unit_raw      = nibbles[12]                           # d13

    sign = -1 if sign_nibble == 0x8 else 1
    dp_pos = DP_MAP.get(int(dp_raw, 2), None)
    unit = UNIT_MAP.get(int(unit_raw, 2), "unknown")

    digits_str = "".join(str(d) for d in digit_nibbles)  # e.g. "001750"
    if dp_pos is not None:
        value = sign * (int(digits_str) / (10 ** dp_pos))
    else:
        value = sign * int(digits_str)

    return {
        "value": value,
        "unit": unit,
        "digits": digits_str,
        "sign": sign,
        "raw_frame": frame,
    }


if __name__ == "__main__":
    # ---- Option A: decode a captured line pasted in directly ----
    #test_line = "1111111111111111000000000000000001001100110001000000"
    #try:
    #    print(decode_frame(test_line))
    #except ValueError as e:
    #    print("decode error:", e)

    #---- Option B: read live from the serial port ----
    ser = serial.Serial('/dev/ttyACM0', 115200, timeout=1)  # match your actual settings
    while True:
        line = ser.readline().decode('ascii', errors='ignore').strip()
        if not line:
            continue
        try:
            print(decode_frame(line)["value"])
        except ValueError as e:
            print("skip:", e, line)

