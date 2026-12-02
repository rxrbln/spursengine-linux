# SPE compute examples

Copyright © 2026, René Rebe <rene@exactco.de>

SPU programs for the SpursEngine (libspurs, `tools/ps3-spe-test/ps3spe.hpp`)
which use only arguments, mailboxes and DMA, as under libspe2 on the PS3 (not
yet run there). Each host program compares the card with independent host code
or published vectors and exits 1 on a mismatch. `make` in a directory, the
README there has the measurements and the survey of existing open source code.

| Directory | Contents |
|---|---|
| [crypto](crypto/README.md) | ChaCha20, AES-128-CTR, SHA-256, PBKDF2-HMAC-SHA256 |
| [math](math/README.md) | SGEMM, FFT, Monte Carlo, double precision, rounding |
| [image](image/README.md) | blur, Sobel, median, bilateral, Lanczos scaling |
| [simulation](simulation/README.md) | n-body, lattice Boltzmann |
| [audio](audio/README.md) | binaural virtual surround by FFT convolution, 5.1 panner |

Single precision on the SPE truncates: long sums drift unless compensated
(simulation, audio).
