## How it works

This ASIC design implements an **8-Bit x 8-Bit Signed Radix-4 Booth Multiplier** using **Quaternary Signed-Digit (QSD)** carry-free arithmetic, unified with a **6-operation QSD Arithmetic ALU** (`ADD`, `SUB`, `INC`, `DEC`, `NEG`, `MUL`).

- **Stage 1 (`booth_radix4_ppg`):** Encodes overlapping 3-bit windows of the multiplier into factors `{-2, -1, 0, +1, +2}`, cutting partial products from 8 down to 4.
- **Stage 2 (`bin_to_qsd`):** Pure-wiring conversion (zero logic delay) from 16-bit 2's complement into 8 signed QSD digits `{-3..+3}`.
- **Stage 3 (`qsd_reduction_tree` & `qsd_adder`):** Two-step constant-time `O(1)` carry-free addition (`IS in [-2..+2]`, `IC in [-1..+1]`, then `Z = IS + IC_prev`).
- **Stage 4 (`qsd_to_bin`):** Positive/negative vector separation (`P = Z+ - Z-`) producing the final 16-bit 2's complement result.

## How to test

1. Apply reset (`rst_n = 0`), then release (`rst_n = 1`).
2. Drive operand **A** on `ui_in[7:0]` with `uio_in[0] = 1` (`load_a`) for one clock cycle.
3. Drive operand **B** on `ui_in[7:0]` with `uio_in[1] = 1` (`load_b`) for one clock cycle.
4. Select `op[2:0]` on `uio_in[4:2]` (`000=ADD, 001=SUB, 010=INC, 011=DEC, 100=NEG, 101=MUL`).
5. Read the low byte (`result[7:0]`) on `uo_out` when `uio_in[5] = 0`, and the high byte (`result[15:8]`) when `uio_in[5] = 1`. Status flags appear on `uio_out[6]` (`zero_flag`) and `uio_out[7]` (`neg_flag`).
