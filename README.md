# Low-Power IoT Stream Processing Accelerator

A Verilog accelerator for DES encryption and decryption, and for arithmetic encoding and decoding. The core accepts an 8-bit input stream and returns results on a 128-bit output interface. This repository contains the RTL from my final CVSD HW4 submission, revision R339.

| `fn_sel` | Operation |
| --- | --- |
| 1 | DES encryption |
| 2 | DES decryption |
| 3 | Arithmetic encoding |
| 4 | Arithmetic decoding |

## Design

I focused on reusing storage and reducing switching between operations. The arithmetic encoder reuses the same register bank for symbol counts and the cumulative distribution table because those values are needed in different phases. Selected register banks use clock gating, and the DES S-box inputs are held at zero while the datapath is idle.

- [`rtl/IOTDF.v`](rtl/IOTDF.v) implements the top-level interface, control logic, and datapaths.
- [`rtl/b0_packer.v`](rtl/b0_packer.v) packs variable-length encoder output into 128-bit words.
- [`rtl/des_functions.vh`](rtl/des_functions.vh) contains the DES permutations and S-box logic.
- The two `icg_*_functional.v` files provide behavioral clock-gate models for RTL simulation.

## Results

The submitted design used a **14.12 ns** clock period. The ADFP regression reported **293 passing checks**, including RTL and gate-level simulation. See [RESULTS.md](RESULTS.md) for the per-mode measurements and the edge cases covered during verification.
