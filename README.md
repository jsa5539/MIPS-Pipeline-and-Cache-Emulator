# MIPS Pipeline and Cache Emulator

This project is a cycle-level MIPS processor simulator written in C. It loads a raw MIPS binary into simulated main memory and executes it through a five-stage pipeline while modeling data hazards, control hazards, and a set-associative cache.

The simulator is intended for computer architecture experiments and makes pipeline behavior and cache performance visible through a detailed execution trace and final statistics.

## Features

- Five-stage pipeline: IF, ID, EX, MEM, and WB
- Register forwarding for ALU results
- Load-use hazard detection with pipeline stalls
- Branch and jump handling with pipeline flushes and a delay-slot model
- 32 general-purpose MIPS registers
- 16 MiB of simulated main memory
- Unified instruction/data cache with separate fetch and data accounting
- Configurable cache size and associativity
- LRU replacement within each cache set
- Write-back cache behavior with dirty-line writebacks
- Cold, conflict, and capacity cache-miss classification
- Cache miss penalties and AMAT calculation
- Optional per-cycle pipeline/register/memory trace

## Supported Instructions

The currently implemented instruction subset is:

| Category | Instructions |
| --- | --- |
| R-type | `SLL`, `JR`, `JALR`, `ADDU`, `SUBU`, `SLT` |
| I-type | `BEQ`, `BNE`, `ADDIU`, `SLTI`, `ORI`, `LUI`, `LW`, `SW` |
| J-type | `J`, `JAL` |

Instructions outside this subset are reported as unsupported.

## Hardware Model

The default simulated configuration is:

- Main memory: 16 MiB
- Cache size: 256 bytes
- Cache line size: 64 bytes
- Associativity: 4-way set associative
- Cache hit latency: 1 cycle
- Main-memory line-transfer latency: 1000 cycles
- Initial stack pointer (`r29`): `0x00100000`

The cache uses write-back behavior and LRU replacement. Instruction fetches and data accesses share the cache, while their statistics are reported separately.

## Building

Compile the simulator with any C compiler that supports standard C:

```bash
gcc -std=c11 -O2 -o mips_simulator src/mips_simulator.c
```

To build without the per-cycle trace, define `NO_TRACE`:

```bash
gcc -std=c11 -O2 -DNO_TRACE -o mips_simulator src/mips_simulator.c
```

## Running

With no arguments, the simulator loads `test_prog/simple.bin`:

```bash
./mips_simulator
```

To run another binary:

```bash
./mips_simulator test_prog/fib.bin
```

To specify the cache size and associativity:

```bash
./mips_simulator test_prog/fib.bin 512 8
```

The command-line format is:

```text
./mips_simulator [binary [cache_bytes ways]]
```

Valid cache sizes are `64`, `128`, `256`, and `512` bytes. The number of ways must be a power of two and cannot exceed the number of cache lines.

## Output

When tracing is enabled, the simulator prints changes after every pipeline cycle, including:

- Program-counter updates
- Register writes
- Stores to simulated memory
- Changes to the `IF/ID`, `ID/EX`, `EX/MEM`, and `MEM/WB` pipeline registers

At the end of execution, it reports the return value in `r2`, ideal and pipeline cycle counts, instruction-type counts, stalls, flushes, cache hits and misses, miss classifications, writebacks, miss rate, AMAT, and memory-stall cycles.

## Test Programs

The `test_prog` directory contains example programs and their prebuilt binary files, including:

- `simple.bin`
- `simple2.bin`
- `simple3.bin`
- `simple4.bin`
- `fib.bin`
- `gcd.bin`
- `input4.bin`

The `.c` and `.mips.asm` files provide source and assembly references for several of the examples.

## Notes

- Input binaries are loaded starting at address `0x00000000`.
- Memory accesses must be word-aligned and remain within simulated memory.
- The simulator uses big-endian byte ordering when reading and writing 32-bit words.
- Execution halts when the simulator reaches its reserved halt return address and the pipeline has drained.
