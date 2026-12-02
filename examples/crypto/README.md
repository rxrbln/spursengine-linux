# Crypto on the SPEs

Published standard algorithms as bulk workloads, on self-generated data:

| File | Content |
|---|---|
| `spu/chacha20.c` | ChaCha20 (RFC 8439), 8 blocks at once |
| `spu/aes.c` | AES-128-CTR (FIPS 197, SP 800-38A), 8 blocks at once; SubBytes by byte shuffles over the whole S-box, no data-dependent load address |
| `spu/sha256.c` | SHA-256 (FIPS 180-4), 4 independent messages side by side; a lane that ends takes the next message, any number and length |
| `spu/pbkdf2.c` | the iterations of PBKDF2-HMAC-SHA256 (RFC 8018), 4 blocks side by side; the host does the HMAC key setup and U1 |
| `spu/main.c` | job loop: EA through the inbound mailbox, result block, number to the interrupting mailbox |
| `ref.c` | host reference in plain C (T-table AES, scalar SHA-256 and ChaCha20) and AES-NI |
| `crypto-test.cpp` | host side: segments, distribution over the SPEs, tests, measurement |

The SPU program only uses mailboxes, MFC DMA and the decrementer. It has not
been run on a PS3.

    make                                          # into objs/examples/crypto
    crypto-test host                              # reference vectors, x86 speed, no card
    crypto-test test crypto_spu.elf [seed]        # vectors and random data on the card
    crypto-test bench crypto_spu.elf [seed]       # 1, 2, 4 SPEs, outputs checked

Exit code 1 on any mismatch. `test` runs the published vectors (RFC 8439 2.3.2
and 2.4.2, FIPS 197 C.1, SP 800-38A F.5.1, SHA-256 of "", "abc", 56 bytes and
10^6 "a", RFC 7914 section 11) on one SPE, then 384 random checks on each of 1, 2
and 4 SPEs (2 SPEs with 64 KiB segments, so messages continue across them).

## Measured

MHX-C1, SPEs at 1.5 GHz, host AMD FX-6100. Compute: mailbox to last answer.
SPU code: GCC 16.2 -O3. One run of the final build. MB = 10^6 bytes.

| Workload | 1 SPE | 2 SPEs | 4 SPEs | Cycles/byte, 1 SPE |
|---|---|---|---|---|
| ChaCha20, 64 MiB | 401 MB/s | 769 | 1475 | 3.7 |
| AES-128-CTR, 64 MiB | 127 MB/s | 253 | 504 | 11.8 |
| SHA-256, 4096 x 16 KiB | 172 MB/s | 338 | 634 | 8.7 |
| SHA-256, 16384 x 1 KiB | 136 MB/s | 261 | 501 | 11.1 |
| SHA-256, one 8 MiB message (1 lane) | 44 MB/s | 44 | 44 | 33.8 |
| PBKDF2, 48 keys of 32 bytes, c = 50000 | 1.43 M iterations/s | 2.85 | 5.70 | |

Transfers: 64 MiB to the card 0.45 .. 0.46 s (about 147 MB/s), back 0.36 ..
0.37 s (about 182 MB/s). With both, in sequence and not overlapped, ChaCha20 on
4 SPEs is 78 MB/s and AES 71 MB/s: the PCIe x1 link, not the SPEs, is the
limit, and one x86 core is faster. Hashing (no data back) reaches 120 MB/s on
4 SPEs, about one x86 core in plain C. PBKDF2 has no transfer to speak of.

One FX-6100 thread (no SHA-NI on this CPU), `ref.c` with GCC 16.1 `-O3` for baseline x86-64:

| Workload | Plain C | Hardware instructions | OpenSSL 3.6.4 (assembly, 16 KiB, 1 s) |
|---|---|---|---|
| ChaCha20 | 340 MB/s | | 1793 MB/s |
| AES-128-CTR | 184 MB/s (T-tables) | 1519 MB/s (AES-NI, `ref.c`) | 5122 MB/s (AES-NI) |
| SHA-256 | 116 MB/s | none on this CPU | 272 MB/s |
| PBKDF2 | 0.87 M iterations/s | none on this CPU | not measured |

The x86 figures varied by about 7 % between two runs.

## Existing Cell code

| Source | Licence | Content |
|---|---|---|
| [curve25519-cbe](https://cryptojedi.org/crypto/data/curve25519-cbe-20090331.tar.gz) (Costigan, Schwabe) | public domain | X25519 for one SPE, C and qhasm assembly; only needs an eBATS `crypto_scalarmult.h`, looks portable |
| [ssvb/cpuminer](https://github.com/ssvb/cpuminer) | GPL-2 | scrypt (Salsa20/8, PBKDF2) with SPU C and assembly, `scrypt-cell-spu*` |
| [verement/cellminer](https://github.com/verement/cellminer) | GPL-2 | double SHA-256 of one fixed 80-byte header format, 4 lanes, intrinsics; specialised |
| [brichard19/cbe-crypto](https://github.com/brichard19/cbe-crypto) | none stated: do not copy | AES-128 (shuffle S-box), SHA-1, Eclipse Cell SDK project |
| CellBuzz `rc5` (David Bader's research group) | BSD 3-Clause | RC5 encryption and decryption for libspe2 |

Papers without code found: Bos, Casati, Osvik, "Multi-Stream Hashing on the
PlayStation 3" (SHA-256 8.18 cycles/byte per SPE); Osvik, Bos, Stefan,
Canright, "Fast Software AES Encryption" (AES-128 11.3 cycles/byte). IBM's MPM
big number library came with the Cell SDK; its licence is unconfirmed, not used.
No code of these was used here.
