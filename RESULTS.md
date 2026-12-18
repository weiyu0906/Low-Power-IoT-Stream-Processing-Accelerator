# Results

These measurements are from revision R339, the version I submitted for CVSD HW4. The synthesis clock period was **14.12 ns** and the reported cell area was **71,355.30 µm²**.

| Operation | Simulation time (ns) | Estimated power (mW) |
| --- | ---: | ---: |
| DES encryption | 15,644.96 | 0.66848 |
| DES decryption | 15,644.96 | 0.65740 |
| Arithmetic encoding | 80,243.96 | 0.50385 |
| Arithmetic decoding | 33,633.84 | 0.47257 |

The execution time depends on the stimulus for each mode. Power was estimated from simulation activity.

## Verification

The final ADFP regression reported **293 passing checks** across the supplied patterns and additional cases. The extra patterns targeted encoder output crossing a 128-bit boundary, long runs of pending arithmetic coding bits, and reset during an active transfer.

Reset exposed a mistake in my own checker. I had expected `busy` to be low while reset was asserted, but the interface requires `busy = 1` and `valid = 0`. I corrected the expectation, updated the RTL, and reran the reset probes at RTL and with both maximum and minimum gate delays.
