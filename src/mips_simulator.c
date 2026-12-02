#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Simulated hardware configuration
#define MEM_SIZE (1u << 24) // 16 MiB of main memory
#define HALT_PC 0xFFFFFFFFu
#define CACHE_LINE_SIZE 64u // 64 bytes per cache line
// Unified cache with separate IF and data ports. Hits overlap within a cycle.
 // Blocking line transfers share one memory channel and their penalties add.
#define MAX_LINES 8u
static unsigned int cache_size = 256;
static unsigned int ways = 4;
#define CACHE_HIT_LATENCY 1u
#define MEMORY_ACCESS_LATENCY 1000u

#ifdef NO_TRACE
#define TRACE_ENABLED 0
#else
#define TRACE_ENABLED 1
#endif

typedef enum {
    CLASS_NONE = 0,
    CLASS_R,
    CLASS_I,
    CLASS_J
} InstrClass;

typedef struct {
    unsigned char opcode;
    unsigned char rs;
    unsigned char rt;
    unsigned char rd;
    unsigned char shamt;
    unsigned char funct;
    unsigned int imm;
    unsigned int addr;
} Decoded;

typedef struct {
    unsigned long long executed;
    unsigned long long r_type;
    unsigned long long i_type;
    unsigned long long j_type;
    unsigned long long memory_access;
    unsigned long long branch_count;
    unsigned long long taken_branch_count;
    unsigned long long jump_count;
    unsigned long long stall_count;
    unsigned long long flush_count;
    unsigned long long cache_access;
    unsigned long long cache_hit;
    unsigned long long cache_miss;
    unsigned long long writebacks, capacity_miss, register_writes;
    unsigned long long fetch_access, fetch_hits;
    unsigned long long cache_cold_miss;
    unsigned long long cache_conflict_miss;
    unsigned long long memory_stall_cycles;
} Stats;

typedef struct {
    int valid;
    int dirty;
    unsigned int tag;
    unsigned int block_addr;
    unsigned long long last_used;
    unsigned char data[CACHE_LINE_SIZE];
} CacheLine;

typedef struct {
    unsigned int pc;
    unsigned int instr;
    int valid;
} IF_ID;

typedef struct {
    unsigned int pc;
    unsigned int instr;
    Decoded d;
    unsigned int rs_value;
    unsigned int rt_value;
    int valid;
} ID_EX;

typedef struct {
    unsigned int pc;
    unsigned int instr;
    Decoded d;
    unsigned int alu_result;
    unsigned int rt_value;
    unsigned int write_reg;
    int reg_write;
    int mem_read;
    int mem_write;
    int mem_to_reg;
    InstrClass instr_class;
    int is_branch;
    int is_taken_branch;
    int is_jump;
    int is_mem_op;
    int valid;
} EX_MEM;

typedef struct {
    unsigned int pc;
    unsigned int instr;
    unsigned int alu_result;
    unsigned int mem_data;
    unsigned int write_reg;
    int reg_write;
    int mem_to_reg;
    InstrClass instr_class;
    int is_branch;
    int is_taken_branch;
    int is_jump;
    int is_mem_op;
    int valid;
} MEM_WB;

static unsigned int pc = 0;
static unsigned int R[32];
static unsigned char memory[MEM_SIZE];
static Stats stats;

static IF_ID if_id;
static ID_EX id_ex;
static EX_MEM ex_mem;
static MEM_WB mem_wb;
static CacheLine cache[MAX_LINES];

static unsigned long long pipeline_cycle = 0;
// Same-capacity fully associative LRU reference for 3C miss classification.
static unsigned char seen[MEM_SIZE / CACHE_LINE_SIZE];
static struct { unsigned int block; unsigned long long used; } reference[MAX_LINES];

static unsigned long long cache_time = 0;
static unsigned int last_cache_penalty = 0;
static int last_store_valid = 0;
static unsigned int last_store_addr = 0;
static unsigned int last_store_value = 0;

// Track the pending jump or branch target across the delay slot.
static int branch_redirect_pending = 0;
static unsigned int branch_target_pc = 0;

static void initialization(void);
static int load_program(const char *path);
static void run(void);
static Decoded decode(unsigned int instr);
static void cache_initialization(void);
static CacheLine *cache_lookup(unsigned int addr, int is_write);
static void cache_fill_line(CacheLine *line, unsigned int block_addr, unsigned int tag);
static void cache_writeback_line(CacheLine *line);
static unsigned int read_word(unsigned int addr);
static void write_word(unsigned int addr, unsigned int value);
static int check_address(unsigned int addr, unsigned int size);
static int sign_extend16(unsigned int value);
static int uses_rs(Decoded d);
static int uses_rt(Decoded d);
static int load_use_hazard(void);
static unsigned int forwarded_value(unsigned int reg, unsigned int original);
static void retire(MEM_WB *wb);
static void print_cycle_changes(unsigned int before_pc,
                                const unsigned int before_regs[32],
                                IF_ID before_if_id,
                                ID_EX before_id_ex,
                                EX_MEM before_ex_mem,
                                MEM_WB before_mem_wb);
static void print_latch_if_id(const char *name, IF_ID before, IF_ID after);
static void print_latch_id_ex(const char *name, ID_EX before, ID_EX after);
static void print_latch_ex_mem(const char *name, EX_MEM before, EX_MEM after);
static void print_latch_mem_wb(const char *name, MEM_WB before, MEM_WB after);
static void print_final_stats(void);

int main(int argc, char *argv[]) {
    const char *program_path = "test_prog/simple.bin";

    if (argc >= 2) {
        program_path = argv[1];
    }

    if (argc != 1 && argc != 2 && argc != 4) {
        fprintf(stderr, "Usage: %s [binary [cache_bytes ways]]\n", argv[0]);
        return 1;
    }
    if (argc == 4) {
        char *end;
        unsigned long size = strtoul(argv[2], &end, 10);
        if (*end || !size || size > MAX_LINES * CACHE_LINE_SIZE ||
            size < CACHE_LINE_SIZE || (size & (size - 1))) {
            fprintf(stderr, "Cache size must be 64, 128, 256 or 512 bytes.\n");
            return 1;
        }
        unsigned long assoc = strtoul(argv[3], &end, 10);
        if (*end || !assoc || assoc > size / CACHE_LINE_SIZE || (assoc & (assoc - 1))) {
            fprintf(stderr, "Ways must be a power of two within the cache line count.\n");
            return 1;
        }
        cache_size = (unsigned int)size;
        ways = (unsigned int)assoc;
    }
    initialization();
    if (!load_program(program_path)) {
        return 1;
    }

    run();
    return 0;
}

static void initialization(void) {
    memset(memory, 0, sizeof(memory));
    memset(R, 0, sizeof(R));
    memset(&stats, 0, sizeof(stats));
    memset(&if_id, 0, sizeof(if_id));
    memset(&id_ex, 0, sizeof(id_ex));
    memset(&ex_mem, 0, sizeof(ex_mem));
    memset(&mem_wb, 0, sizeof(mem_wb));
    cache_initialization();

    pc = 0;
    R[31] = HALT_PC;    // Returning to the initial return address halts the simulator.
    R[29] = 0x100000;   // Initial stack pointer
    pipeline_cycle = 0;
    cache_time = 0;
    last_cache_penalty = 0;
    branch_redirect_pending = 0;
    branch_target_pc = 0;
}

static int load_program(const char *path) {
    FILE *fp = fopen(path, "rb");
    size_t bytes_read;
    int extra = EOF;

    if (fp == NULL) {
        printf("failed to open binary: %s\n", path);
        return 0;
    }

    bytes_read = fread(memory, 1, MEM_SIZE, fp);
    if (bytes_read == MEM_SIZE) {
        extra = fgetc(fp);
    }
    fclose(fp);

    if (bytes_read == MEM_SIZE && extra != EOF) {
        printf("program is larger than available memory\n");
        return 0;
    }

    return 1;
}

static void run(void) {
    while (pc != HALT_PC || if_id.valid || id_ex.valid || ex_mem.valid || mem_wb.valid) {
        unsigned int before_pc = pc;
        unsigned int before_regs[32];
        IF_ID before_if_id = if_id;
        ID_EX before_id_ex = id_ex;
        EX_MEM before_ex_mem = ex_mem;
        MEM_WB before_mem_wb = mem_wb;

        IF_ID next_if_id = {0};
        ID_EX next_id_ex = {0};
        EX_MEM next_ex_mem = {0};
        MEM_WB next_mem_wb = {0};
        unsigned int next_pc = pc;
        int stall = 0;
        unsigned long long extra_cycle_penalty = 0;
        
        int current_cycle_redirect = 0;
        unsigned int redirect_pc = 0;

        memcpy(before_regs, R, sizeof(R));
        last_store_valid = 0;

        //WB Stage
        if (mem_wb.valid) {
            unsigned int value = mem_wb.mem_to_reg ? mem_wb.mem_data : mem_wb.alu_result;
            if (mem_wb.reg_write && mem_wb.write_reg != 0) {
                stats.register_writes++;
                R[mem_wb.write_reg] = value;
            }
            retire(&mem_wb);
        }

        //MEM Stage
        if (ex_mem.valid) {
            next_mem_wb.pc = ex_mem.pc;
            next_mem_wb.instr = ex_mem.instr;
            next_mem_wb.alu_result = ex_mem.alu_result;
            next_mem_wb.write_reg = ex_mem.write_reg;
            next_mem_wb.reg_write = ex_mem.reg_write;
            next_mem_wb.mem_to_reg = ex_mem.mem_to_reg;
            next_mem_wb.instr_class = ex_mem.instr_class;
            next_mem_wb.is_branch = ex_mem.is_branch;
            next_mem_wb.is_taken_branch = ex_mem.is_taken_branch;
            next_mem_wb.is_jump = ex_mem.is_jump;
            next_mem_wb.is_mem_op = ex_mem.is_mem_op;
            next_mem_wb.valid = 1;

            if (ex_mem.mem_read) {
                next_mem_wb.mem_data = read_word(ex_mem.alu_result);
                extra_cycle_penalty += last_cache_penalty;
            }
            if (ex_mem.mem_write) {
                write_word(ex_mem.alu_result, ex_mem.rt_value);
                extra_cycle_penalty += last_cache_penalty;
            }
        }

        //EX Stage
        if (id_ex.valid) {
            Decoded d = id_ex.d;
            int imm_se = sign_extend16(d.imm);
            unsigned int rs_value = forwarded_value(d.rs, id_ex.rs_value);
            unsigned int rt_value = forwarded_value(d.rt, id_ex.rt_value);

            next_ex_mem.pc = id_ex.pc;
            next_ex_mem.instr = id_ex.instr;
            next_ex_mem.d = d;
            next_ex_mem.rt_value = rt_value;
            next_ex_mem.instr_class = (d.opcode == 0) ? CLASS_R :
                                      ((d.opcode == 0x02 || d.opcode == 0x03) ? CLASS_J : CLASS_I);
            next_ex_mem.valid = 1;

            if (d.opcode == 0) {
                switch (d.funct) {
                    case 0x00: // SLL
                        next_ex_mem.alu_result = rt_value << d.shamt;
                        next_ex_mem.write_reg = d.rd;
                        next_ex_mem.reg_write = 1;
                        break;
                    case 0x08: // JR
                        next_ex_mem.is_jump = 1;
                        branch_redirect_pending = 1;
                        branch_target_pc = rs_value;
                        break;
                    case 0x09: // JALR
                        next_ex_mem.is_jump = 1;
                        next_ex_mem.alu_result = id_ex.pc + 8;
                        next_ex_mem.write_reg = d.rd;
                        next_ex_mem.reg_write = 1;
                        branch_redirect_pending = 1;
                        branch_target_pc = rs_value;
                        break;
                    case 0x21: // ADDU
                        next_ex_mem.alu_result = rs_value + rt_value;
                        next_ex_mem.write_reg = d.rd;
                        next_ex_mem.reg_write = 1;
                        break;
                    case 0x23: // SUBU
                        next_ex_mem.alu_result = rs_value - rt_value;
                        next_ex_mem.write_reg = d.rd;
                        next_ex_mem.reg_write = 1;
                        break;
                    case 0x2A: // SLT
                        next_ex_mem.alu_result = ((int)rs_value < (int)rt_value) ? 1u : 0u;
                        next_ex_mem.write_reg = d.rd;
                        next_ex_mem.reg_write = 1;
                        break;
                    default:
                        printf("unsupported R-type funct: 0x%02X at PC=0x%08X\n", d.funct, id_ex.pc);
                        exit(1);
                }
            } else if (d.opcode == 0x02 || d.opcode == 0x03) { // J, JAL
                unsigned int target = ((id_ex.pc + 4) & 0xF0000000u) | (d.addr << 2);
                next_ex_mem.is_jump = 1;
                branch_redirect_pending = 1;
                branch_target_pc = target;

                if (d.opcode == 0x03) { // JAL
                    next_ex_mem.alu_result = id_ex.pc + 8;
                    next_ex_mem.write_reg = 31;
                    next_ex_mem.reg_write = 1;
                }
            } else {
                switch (d.opcode) {
                    case 0x04: // BEQ
                        next_ex_mem.is_branch = 1;
                        if (rs_value == rt_value) {
                            next_ex_mem.is_taken_branch = 1;
                            branch_redirect_pending = 1;
                            branch_target_pc = id_ex.pc + 4 + (unsigned int)(imm_se * 4);
                        }
                        break;
                    case 0x05: // BNE
                        next_ex_mem.is_branch = 1;
                        if (rs_value != rt_value) {
                            next_ex_mem.is_taken_branch = 1;
                            branch_redirect_pending = 1;
                            branch_target_pc = id_ex.pc + 4 + (unsigned int)(imm_se * 4);
                        }
                        break;
                    case 0x09: // ADDIU
                        next_ex_mem.alu_result = rs_value + (unsigned int)imm_se;
                        next_ex_mem.write_reg = d.rt;
                        next_ex_mem.reg_write = 1;
                        break;
                    case 0x0A: // SLTI
                        next_ex_mem.alu_result = ((int)rs_value < imm_se) ? 1u : 0u;
                        next_ex_mem.write_reg = d.rt;
                        next_ex_mem.reg_write = 1;
                        break;
                    case 0x0D: // ORI
                        next_ex_mem.alu_result = rs_value | d.imm;
                        next_ex_mem.write_reg = d.rt;
                        next_ex_mem.reg_write = 1;
                        break;
                    case 0x0F: // LUI
                        next_ex_mem.alu_result = d.imm << 16;
                        next_ex_mem.write_reg = d.rt;
                        next_ex_mem.reg_write = 1;
                        break;
                    case 0x23: // LW
                        next_ex_mem.alu_result = rs_value + (unsigned int)imm_se;
                        next_ex_mem.write_reg = d.rt;
                        next_ex_mem.reg_write = 1;
                        next_ex_mem.mem_read = 1;
                        next_ex_mem.mem_to_reg = 1;
                        next_ex_mem.is_mem_op = 1;
                        break;
                    case 0x2B: // SW
                        next_ex_mem.alu_result = rs_value + (unsigned int)imm_se;
                        next_ex_mem.rt_value = rt_value;
                        next_ex_mem.mem_write = 1;
                        next_ex_mem.is_mem_op = 1;
                        break;
                    default:
                        printf("unsupported I-type opcode: 0x%02X at PC=0x%08X\n", d.opcode, id_ex.pc);
                        exit(1);
                }
            }
        }

        //ID (Decode) & IF Stage Control
        stall = load_use_hazard();

        if (stall) {
            next_id_ex.valid = 0;
            next_if_id = if_id; // Hold the IF/ID latch during the stall.
            next_pc = pc;       // Keep the program counter at its current address.
            stats.stall_count++;
        } else {
            if (branch_redirect_pending) {
                current_cycle_redirect = 1;
                redirect_pc = branch_target_pc;
                branch_redirect_pending = 0; // Clear the pending redirect.
            }

            if (if_id.valid) {
                next_id_ex.pc = if_id.pc;
                next_id_ex.instr = if_id.instr;
                next_id_ex.d = decode(if_id.instr);
                next_id_ex.rs_value = R[next_id_ex.d.rs];
                next_id_ex.rt_value = R[next_id_ex.d.rt];
                next_id_ex.valid = 1;
            }

            if (current_cycle_redirect) {
                next_if_id.valid = 0;
                next_pc = redirect_pc;
                stats.flush_count++;
            } else if (pc != HALT_PC) {
                if (check_address(pc, 4)) {
                    next_if_id.pc = pc;
                    unsigned long long hits_before = stats.cache_hit;
                    next_if_id.instr = read_word(pc);
                    stats.fetch_access++;
                    stats.fetch_hits += stats.cache_hit - hits_before;
                    extra_cycle_penalty += last_cache_penalty;
                    next_if_id.valid = 1;
                    next_pc = pc + 4;
                } else {
                    next_if_id.valid = 0;
                    fprintf(stderr, "Invalid instruction address 0x%08X (%s)\n", pc,
                            pc % 4 ? "unaligned" : "outside memory");
                    exit(EXIT_FAILURE);
                }
            } else {
                next_if_id.valid = 0;
                next_pc = HALT_PC;
            }
        }

        R[0] = 0;

        if_id = next_if_id;
        id_ex = next_id_ex;
        ex_mem = next_ex_mem;
        mem_wb = next_mem_wb;
        pc = next_pc;

        stats.memory_stall_cycles += extra_cycle_penalty;
        pipeline_cycle += 1 + extra_cycle_penalty;
        if (TRACE_ENABLED) {
            print_cycle_changes(before_pc, before_regs, before_if_id, before_id_ex, before_ex_mem, before_mem_wb);
        }
    }

    print_final_stats();
}

static Decoded decode(unsigned int instr) {
    Decoded d;
    d.opcode = (unsigned char)(instr >> 26);
    d.rs = (unsigned char)((instr >> 21) & 0x1Fu);
    d.rt = (unsigned char)((instr >> 16) & 0x1Fu);
    d.rd = (unsigned char)((instr >> 11) & 0x1Fu);
    d.shamt = (unsigned char)((instr >> 6) & 0x1Fu);
    d.funct = (unsigned char)(instr & 0x3Fu);
    d.imm = instr & 0xFFFFu;
    d.addr = instr & 0x03FFFFFFu;
    return d;
}

static void cache_initialization(void) {
    memset(reference, 0, sizeof(reference));
    memset(seen, 0, sizeof(seen));
    memset(cache, 0, sizeof(cache));
}

static CacheLine *cache_lookup(unsigned int addr, int is_write) {
    unsigned int block_addr = addr / CACHE_LINE_SIZE;
    unsigned int set_index = block_addr % (cache_size / CACHE_LINE_SIZE / ways);
    unsigned int tag = block_addr / (cache_size / CACHE_LINE_SIZE / ways);
    CacheLine *victim = &cache[set_index * ways];
    unsigned int i;

    unsigned int slot = 0;
    int reference_hit = 0;
    for (i = 0; i < cache_size / CACHE_LINE_SIZE; i++) {
        if (reference[i].used && reference[i].block == block_addr) {
            reference_hit = 1;
            slot = i;
            break;
        }
        if (reference[i].used < reference[slot].used) slot = i;
    }
    reference[slot].block = block_addr;
    reference[slot].used = cache_time + 1;
    (void)is_write;
    stats.cache_access++;
    cache_time++;
    last_cache_penalty = 0;

    for (i = 0; i < ways; i++) {
        CacheLine *line = &cache[set_index * ways + i];
        if (line->valid && line->tag == tag) {
            stats.cache_hit++;
            line->last_used = cache_time;
            return line;
        }
    }

    stats.cache_miss++;
    if (!seen[block_addr]) stats.cache_cold_miss++;
    else if (reference_hit) stats.cache_conflict_miss++;
    else stats.capacity_miss++;
    seen[block_addr] = 1;
    last_cache_penalty = MEMORY_ACCESS_LATENCY;

    for (i = 0; i < ways; i++) {
        CacheLine *line = &cache[set_index * ways + i];
        if (!line->valid) {

            victim = line;
            cache_fill_line(victim, block_addr, tag);
            return victim;
        }
        if (line->last_used < victim->last_used) {
            victim = line;
        }
    }

    cache_writeback_line(victim);
    cache_fill_line(victim, block_addr, tag);
    return victim;
}

static void cache_fill_line(CacheLine *line, unsigned int block_addr, unsigned int tag) {
    unsigned int base = block_addr * CACHE_LINE_SIZE;
    memcpy(line->data, &memory[base], CACHE_LINE_SIZE);
    line->valid = 1;
    line->dirty = 0;
    line->tag = tag;
    line->block_addr = block_addr;
    line->last_used = cache_time;
}

static void cache_writeback_line(CacheLine *line) {
    unsigned int base;

    if (!line->valid || !line->dirty) {
        return;
    }

    base = line->block_addr * CACHE_LINE_SIZE;
    stats.writebacks++;
    last_cache_penalty += MEMORY_ACCESS_LATENCY;
    memcpy(&memory[base], line->data, CACHE_LINE_SIZE);
    line->dirty = 0;
}

static unsigned int read_word(unsigned int addr) {
    CacheLine *line;
    unsigned int offset;

    if (!check_address(addr, 4)) {
        printf("word read out of bounds: 0x%08X\n", addr);
        exit(1);
    }

    line = cache_lookup(addr, 0);
    offset = addr % CACHE_LINE_SIZE;
    return ((unsigned int)line->data[offset] << 24) |
           ((unsigned int)line->data[offset + 1] << 16) |
           ((unsigned int)line->data[offset + 2] << 8) |
           (unsigned int)line->data[offset + 3];
}

static void write_word(unsigned int addr, unsigned int value) {
    CacheLine *line;
    unsigned int offset;

    if (!check_address(addr, 4)) {
        printf("word write out of bounds: 0x%08X\n", addr);
        exit(1);
    }

    line = cache_lookup(addr, 1);
    offset = addr % CACHE_LINE_SIZE;
    line->data[offset] = (unsigned char)((value >> 24) & 0xFFu);
    line->data[offset + 1] = (unsigned char)((value >> 16) & 0xFFu);
    line->data[offset + 2] = (unsigned char)((value >> 8) & 0xFFu);
    line->data[offset + 3] = (unsigned char)(value & 0xFFu);
    line->dirty = 1;

    last_store_valid = 1;
    last_store_addr = addr;
    last_store_value = value;
}

static int check_address(unsigned int addr, unsigned int size) {
    return (addr % 4 == 0) && (size <= MEM_SIZE) && (addr <= MEM_SIZE - size);
}

static int sign_extend16(unsigned int value) { // Preserve the sign when extending a 16-bit immediate.
    return (value & 0x8000u) ? (int)(value | 0xFFFF0000u) : (int)(value & 0xFFFFu);
}

static int uses_rs(Decoded d) {
    if (d.opcode == 0) {
        return d.funct != 0x00; // SLL
    }
    switch (d.opcode) {
        case 0x04: // BEQ
        case 0x05: // BNE
        case 0x09: // ADDIU
        case 0x0A: // SLTI
        case 0x0D: // ORI
        case 0x23: // LW
        case 0x2B: // SW
            return 1;
        default:
            return 0;
    }
}

static int uses_rt(Decoded d) {
    if (d.opcode == 0) {
        return d.funct != 0x08 && d.funct != 0x09; // JR, JALR
    }
    return d.opcode == 0x04 || d.opcode == 0x05 || d.opcode == 0x2B;
}

static int load_use_hazard(void) {
    Decoded next;
    unsigned int load_reg;

    if (!id_ex.valid || !if_id.valid || id_ex.d.opcode != 0x23) {
        return 0;
    }

    load_reg = id_ex.d.rt;
    if (load_reg == 0) {
        return 0;
    }

    next = decode(if_id.instr);
    return (uses_rs(next) && next.rs == load_reg) ||
           (uses_rt(next) && next.rt == load_reg);
}

static unsigned int forwarded_value(unsigned int reg, unsigned int original) {  // Forward the latest available register value.
    if (reg == 0) {
        return 0;
    }
    if (ex_mem.valid && ex_mem.reg_write && !ex_mem.mem_to_reg && ex_mem.write_reg == reg) {
        return ex_mem.alu_result;
    }
    if (mem_wb.valid && mem_wb.reg_write && mem_wb.write_reg == reg) {
        return mem_wb.mem_to_reg ? mem_wb.mem_data : mem_wb.alu_result;
    }
    return original;
}

static void retire(MEM_WB *wb) {
    stats.executed++;
    if (wb->instr_class == CLASS_R) {
        stats.r_type++;
    } else if (wb->instr_class == CLASS_I) {
        stats.i_type++;
    } else if (wb->instr_class == CLASS_J) {
        stats.j_type++;
    }

    if (wb->is_branch) {
        stats.branch_count++;
        if (wb->is_taken_branch) {
            stats.taken_branch_count++;
        }
    }
    if (wb->is_jump) {
        stats.jump_count++;
    }
    if (wb->is_mem_op) {
        stats.memory_access++;
    }
}

static void print_cycle_changes(unsigned int before_pc,
                                const unsigned int before_regs[32],
                                IF_ID before_if_id,
                                ID_EX before_id_ex,
                                EX_MEM before_ex_mem,
                                MEM_WB before_mem_wb) {
    int i;

    printf("\nCycle %llu\n", pipeline_cycle);
    if (before_pc != pc) {
        printf("PC: 0x%08X -> 0x%08X\n", before_pc, pc);
    }

    for (i = 0; i < 32; i++) {
        if (before_regs[i] != R[i]) {
            printf("R[%d]: 0x%08X -> 0x%08X\n", i, before_regs[i], R[i]);
        }
    }

    if (last_store_valid) {
        printf("MEM[0x%08X] (4 byte): 0x%08X\n", last_store_addr, last_store_value);
    }

    print_latch_if_id("IF/ID", before_if_id, if_id);
    print_latch_id_ex("ID/EX", before_id_ex, id_ex);
    print_latch_ex_mem("EX/MEM", before_ex_mem, ex_mem);
    print_latch_mem_wb("MEM/WB", before_mem_wb, mem_wb);
}

static void print_latch_if_id(const char *name, IF_ID before, IF_ID after) {
    if (memcmp(&before, &after, sizeof(IF_ID)) != 0) {
        printf("%s: valid=%d pc=0x%08X instr=0x%08X\n", name, after.valid, after.pc, after.instr);
    }
}

static void print_latch_id_ex(const char *name, ID_EX before, ID_EX after) {
    if (memcmp(&before, &after, sizeof(ID_EX)) != 0) {
        printf("%s: valid=%d pc=0x%08X instr=0x%08X rs_val=0x%08X rt_val=0x%08X\n",
               name, after.valid, after.pc, after.instr, after.rs_value, after.rt_value);
    }
}

static void print_latch_ex_mem(const char *name, EX_MEM before, EX_MEM after) {
    if (memcmp(&before, &after, sizeof(EX_MEM)) != 0) {
        printf("%s: valid=%d pc=0x%08X instr=0x%08X alu=0x%08X wr=%u rw=%d mr=%d mw=%d\n",
               name, after.valid, after.pc, after.instr, after.alu_result, after.write_reg,
               after.reg_write, after.mem_read, after.mem_write);
    }
}

static void print_latch_mem_wb(const char *name, MEM_WB before, MEM_WB after) {
    if (memcmp(&before, &after, sizeof(MEM_WB)) != 0) {
        printf("%s: valid=%d pc=0x%08X instr=0x%08X alu=0x%08X mem=0x%08X wr=%u rw=%d\n",
               name, after.valid, after.pc, after.instr, after.alu_result, after.mem_data,
               after.write_reg, after.reg_write);
    }
}

static void print_final_stats(void) {
    unsigned long long not_taken = stats.branch_count - stats.taken_branch_count;
    double miss_rate = stats.cache_access ?
                       (double)stats.cache_miss / (double)stats.cache_access : 0.0;
    double amat = (double)CACHE_HIT_LATENCY + (stats.cache_access ? (double)stats.memory_stall_cycles / stats.cache_access : 0.0);

    printf("\nFinal return value (r2): %u\n", R[2]);
    printf("Ideal cycles (one per instruction): %llu\n", stats.executed);
    printf("Pipeline clock cycles: %llu\n", pipeline_cycle);
    printf("Executed instructions: %llu\n", stats.executed);
    printf("R-type instructions: %llu\n", stats.r_type);
    printf("I-type instructions: %llu\n", stats.i_type);
    printf("J-type instructions: %llu\n", stats.j_type);
    printf("Memory operation instructions: %llu\n", stats.memory_access);
    printf("Branch instructions: %llu\n", stats.branch_count);
    printf("Taken branches: %llu\n", stats.taken_branch_count);
    printf("Not-taken branches: %llu\n", not_taken);
    printf("Jump instructions: %llu\n", stats.jump_count);
    printf("Pipeline stalls: %llu\n", stats.stall_count);
    printf("Pipeline flushes: %llu\n", stats.flush_count);
    printf("Cache configuration: %u bytes, %u-byte lines, %u-way set associative\n",
           cache_size, CACHE_LINE_SIZE, ways);
    printf("Register writes: %llu\n", stats.register_writes);
    printf("Instruction fetches / hits: %llu / %llu\n", stats.fetch_access, stats.fetch_hits);
    printf("Data accesses / hits: %llu / %llu\n", stats.cache_access - stats.fetch_access,
           stats.cache_hit - stats.fetch_hits);
    printf("Memory line reads / writebacks: %llu / %llu\n", stats.cache_miss, stats.writebacks);
    printf("Capacity misses: %llu\n", stats.capacity_miss);
    printf("Cache accesses: %llu\n", stats.cache_access);
    printf("Cache hits: %llu\n", stats.cache_hit);
    printf("Cache misses: %llu\n", stats.cache_miss);
    printf("Cold misses: %llu\n", stats.cache_cold_miss);
    printf("Conflict misses: %llu\n", stats.cache_conflict_miss);
    printf("Cache miss rate: %.6f\n", miss_rate);
    printf("AMAT: %.2f cycles\n", amat);
    printf("Memory stall cycles: %llu\n", stats.memory_stall_cycles);
}
