// ============================================================================
// tb_linuxsoc.cpp — Cycle-Accurate Verilator DDR3 AXI4 Testbench
// ============================================================================
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <string>
#include <vector>

#include "Vzynqooo_linuxsoc_top.h"
#include "verilated.h"

struct Elf32_Ehdr {
    uint8_t  e_ident[16];
    uint16_t e_type, e_machine;
    uint32_t e_version, e_entry, e_phoff, e_shoff, e_flags;
    uint16_t e_ehsize, e_phentsize, e_phnum, e_shentsize, e_shnum, e_shstrndx;
};
struct Elf32_Phdr {
    uint32_t p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, p_align;
};

static constexpr uint32_t LOW_RAM_BASE  = 0x00000000u;
static constexpr uint32_t LOW_RAM_SIZE  = 1u * 1024u * 1024u;  // 1 MiB (0x0000_0000..0x000F_FFFF)
static constexpr uint32_t DDR3_BASE     = 0x80000000u;
static constexpr uint32_t DDR3_SIZE     = 128u * 1024u * 1024u; // Match the memory node in the board device tree.

struct MemSystem {
    std::vector<uint8_t> low_ram;
    std::vector<uint8_t> ddr3;

    MemSystem() : low_ram(LOW_RAM_SIZE, 0), ddr3(DDR3_SIZE, 0) {}

    uint8_t* map_ptr(uint32_t addr) {
        if (addr >= DDR3_BASE && (addr - DDR3_BASE) < DDR3_SIZE)
            return &ddr3[addr - DDR3_BASE];
        if (addr < LOW_RAM_SIZE)
            return &low_ram[addr];
        return nullptr;
    }

    uint64_t read64(uint32_t addr) {
        addr &= ~7u;
        uint8_t* p = map_ptr(addr);
        if (!p) return 0;
        uint64_t v = 0;
        std::memcpy(&v, p, 8);
        return v;
    }

    void write64(uint32_t addr, uint64_t data, uint8_t strb) {
        addr &= ~7u;
        uint8_t* p = map_ptr(addr);
        if (!p) return;
        for (int b = 0; b < 8; b++) {
            if (strb & (1u << b)) p[b] = (uint8_t)((data >> (b * 8)) & 0xFFu);
        }
    }

    bool load_elf(const std::string& path, uint32_t& entry_out) {
        std::ifstream f(path, std::ios::binary);
        if (!f) {
            std::fprintf(stderr, "ERROR: cannot open ELF '%s'\n", path.c_str());
            return false;
        }
        std::vector<uint8_t> buf((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if (buf.size() < sizeof(Elf32_Ehdr)) return false;
        Elf32_Ehdr eh;
        std::memcpy(&eh, buf.data(), sizeof(eh));
        if (eh.e_ident[4] != 1 || eh.e_ident[5] != 1 || eh.e_machine != 243 || eh.e_phentsize != sizeof(Elf32_Phdr) || eh.e_ident[0] != 0x7f || eh.e_ident[1] != 'E' || eh.e_ident[2] != 'L' || eh.e_ident[3] != 'F') {
            std::fprintf(stderr, "ERROR: expected a little-endian RISC-V ELF32 image in '%s'\n", path.c_str());
            return false;
        }
        entry_out = eh.e_entry;
        for (uint16_t i = 0; i < eh.e_phnum; i++) {
            size_t off = size_t(eh.e_phoff) + size_t(i) * eh.e_phentsize;
            if (off + sizeof(Elf32_Phdr) > buf.size()) return false;
            Elf32_Phdr ph;
            std::memcpy(&ph, buf.data() + off, sizeof(ph));
            if (ph.p_type != 1 /* PT_LOAD */ || ph.p_memsz == 0) continue;
            uint32_t pa = ph.p_paddr ? ph.p_paddr : ph.p_vaddr;
            if (ph.p_filesz > ph.p_memsz || size_t(ph.p_offset) + ph.p_filesz > buf.size() ||
                uint64_t(pa) + ph.p_memsz > (1ULL << 32)) return false;
            for (uint32_t k = 0; k < ph.p_memsz; k++) {
                uint8_t* dst = map_ptr(pa + k);
                if (!dst) {
                    std::fprintf(stderr, "ERROR: ELF segment out of RAM range at PA 0x%08x\n", pa + k);
                    return false;
                }
                *dst = k < ph.p_filesz ? buf[size_t(ph.p_offset) + k] : 0;
            }
        }
        return true;
    }
};

// Cycle-Accurate 512 KiB 8-Way 32B-Line Zynq-7000 PL310 L2 Cache Model (via PS7 S_AXI_ACP)
struct Pl310L2Model {
    static constexpr uint32_t NUM_SETS = 2048; // 2048 sets x 8 ways x 32 B = 512 KiB
    static constexpr uint32_t NUM_WAYS = 8;
    struct Way { uint32_t tag = 0; bool valid = false; bool dirty = false; };
    Way      ways[NUM_SETS][NUM_WAYS]{};
    uint8_t  rr_ptr[NUM_SETS]{};
    uint64_t rd_hits = 0, rd_misses = 0, wr_hits = 0, wr_misses = 0, evict_wb = 0;

    bool access(uint32_t addr, bool is_write, uint8_t axcache, uint8_t axuser) {
        // Only allocate/cache when PS7 S_AXI_ACP WB-allocate + SCU coherent attributes are set
        if (!((axcache & 0xF) == 0xF && (axuser & 0x1) == 0x1)) {
            if (is_write) wr_misses++; else rd_misses++;
            return false;
        }
        uint32_t set = (addr >> 5) & (NUM_SETS - 1);
        uint32_t tag = addr >> 16;
        for (uint32_t w = 0; w < NUM_WAYS; w++) {
            if (ways[set][w].valid && ways[set][w].tag == tag) {
                if (is_write) { ways[set][w].dirty = true; wr_hits++; }
                else          { rd_hits++; }
                return true;
            }
        }
        // Miss: allocate into invalid way or round-robin victim (PL310 default policy)
        uint32_t vic = NUM_WAYS;
        for (uint32_t w = 0; w < NUM_WAYS; w++) {
            if (!ways[set][w].valid) { vic = w; break; }
        }
        if (vic == NUM_WAYS) {
            vic = rr_ptr[set];
            rr_ptr[set] = (uint8_t)((rr_ptr[set] + 1) & (NUM_WAYS - 1));
            if (ways[set][vic].dirty) evict_wb++;
        }
        ways[set][vic].valid = true;
        ways[set][vic].dirty = is_write;
        ways[set][vic].tag   = tag;
        if (is_write) wr_misses++; else rd_misses++;
        return false;
    }
};

struct AxiReadBurst {
    uint8_t  id;
    uint32_t addr;
    uint8_t  len;
    uint8_t  beat;
    uint64_t ready_cyc;
};

struct AxiWriteBurst {
    uint8_t  id;
    uint32_t addr;
    uint8_t  len;
    uint8_t  beat;
    uint8_t  cache;
    uint8_t  user;
};

struct CommitLog {
    uint64_t cyc;
    uint32_t pc;
    uint8_t  rd;
    uint32_t data;
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    std::string elf_path;
    uint64_t max_cycles = 20000000ULL;
    uint64_t ddr_lat    = 10ULL;
    uint64_t l2_lat     = 10ULL;
    bool use_l2_pl310   = false;
    bool ddr_lat_set    = false;
    bool verbose_trace  = false;
    bool quiet_uart     = false;

    for (int i = 1; i < argc; i++) {
        if (std::strcmp(argv[i], "--max-cycles") == 0 && i + 1 < argc) {
            max_cycles = std::strtoull(argv[++i], nullptr, 0);
        } else if (std::strcmp(argv[i], "--ddr-lat") == 0 && i + 1 < argc) {
            ddr_lat = std::strtoull(argv[++i], nullptr, 0);
            ddr_lat_set = true;
        } else if (std::strcmp(argv[i], "--l2-lat") == 0 && i + 1 < argc) {
            l2_lat = std::strtoull(argv[++i], nullptr, 0);
        } else if (std::strcmp(argv[i], "--l2-pl310") == 0) {
            use_l2_pl310 = true;
        } else if (std::strcmp(argv[i], "--trace") == 0) {
            verbose_trace = true;
        } else if (std::strcmp(argv[i], "--quiet") == 0) {
            quiet_uart = true;
        } else if (argv[i][0] != '-') {
            elf_path = argv[i];
        }
    }
    if (use_l2_pl310 && !ddr_lat_set) ddr_lat = 40ULL;
    if (elf_path.empty()) {
        std::fprintf(stderr, "Usage: %s <elf> [--max-cycles N] [--ddr-lat N] [--l2-pl310] [--l2-lat N] [--trace] [--quiet]\n", argv[0]);
        return 2;
    }

    MemSystem mem;
    Pl310L2Model l2;
    uint64_t acp_violations = 0;
    uint32_t entry_pc = 0;
    if (!mem.load_elf(elf_path, entry_pc)) return 2;

    Vzynqooo_linuxsoc_top* dut = new Vzynqooo_linuxsoc_top;
    dut->clk        = 0;
    dut->clk_2x     = 0;
    dut->rst_n      = 0;
    dut->reset_pc_i = entry_pc;

    dut->m_axi_arready = 1;
    dut->m_axi_rvalid  = 0;
    dut->m_axi_rid     = 0;
    dut->m_axi_rdata   = 0;
    dut->m_axi_rresp   = 0;
    dut->m_axi_rlast   = 0;
    dut->m_axi_awready = 1;
    dut->m_axi_wready  = 0;
    dut->m_axi_bvalid  = 0;
    dut->m_axi_bid     = 0;
    dut->m_axi_bresp   = 0;

    // Exact synchronous 1x + 2x clock cycle (matches MMCME2_BASE 0-deg phase lock!):
    //   Half 0 (T+0.5): clk=0, clk_2x 0->1 (ph0_2x == 1!)
    //   Half 1 (T+1.0): clk 0->1 AND clk_2x 0->1 simultaneously (ph1_2x == 1!)
    auto tick_half0 = [&]() {
        dut->clk = 0; dut->clk_2x = 0; dut->eval();
        dut->clk_2x = 1; dut->eval();
    };
    auto tick_half1 = [&]() {
        dut->clk_2x = 0; dut->eval();
        dut->clk = 1; dut->clk_2x = 1; dut->eval();
    };
    auto step_clk = [&]() {
        tick_half0();
        tick_half1();
    };

    // Reset sequence
    dut->eval();
    for (int i = 0; i < 16; i++) step_clk();
    dut->rst_n = 1;
    dut->eval();

    std::deque<AxiReadBurst> rd_q;
    bool wr_active = false;
    AxiWriteBurst wr_cur{};
    std::deque<uint8_t> b_q;

    bool     exited      = false;
    uint32_t exit_code   = 0xFFFFFFFFu;
    bool     roi_seen1   = false, roi_seen2 = false;
    uint64_t roi_c0 = 0, roi_c1 = 0, roi_i0 = 0, roi_i1 = 0;
    uint64_t last_commit_cyc = 0;
    std::deque<CommitLog> recent_commits;

    uint64_t cyc = 0;
    for (cyc = 0; cyc < max_cycles; cyc++) {
        // 1. Drive AXI4 Slave Outputs BEFORE posedge clk
        dut->m_axi_arready = (rd_q.size() < 8) ? 1 : 0;

        int r_idx = -1;
        for (size_t i = 0; i < rd_q.size(); i++) {
            if (rd_q[i].ready_cyc <= cyc) { r_idx = (int)i; break; }
        }
        if (r_idx >= 0) {
            const auto& rb = rd_q[r_idx];
            dut->m_axi_rvalid = 1;
            dut->m_axi_rid    = rb.id;
            dut->m_axi_rdata  = mem.read64(rb.addr + (uint32_t)rb.beat * 8u);
            dut->m_axi_rresp  = 0;
            dut->m_axi_rlast  = (rb.beat == rb.len) ? 1 : 0;
        } else {
            dut->m_axi_rvalid = 0;
            dut->m_axi_rid    = 0;
            dut->m_axi_rdata  = 0;
            dut->m_axi_rresp  = 0;
            dut->m_axi_rlast  = 0;
        }

        dut->m_axi_awready = (!wr_active && b_q.size() < 4) ? 1 : 0;
        dut->m_axi_wready  = wr_active ? 1 : 0;
        if (!b_q.empty()) {
            dut->m_axi_bvalid = 1;
            dut->m_axi_bid    = b_q.front();
            dut->m_axi_bresp  = 0;
        } else {
            dut->m_axi_bvalid = 0;
            dut->m_axi_bid    = 0;
            dut->m_axi_bresp  = 0;
        }

        // First half-cycle (T+0.5): clk=0, clk_2x rises (ph0_2x == 1!)
        tick_half0();

        // 2. Sample Master Handshakes & DUT Outputs right before T+1.0 rising edge!
        bool ar_fire = dut->m_axi_arvalid && dut->m_axi_arready;
        uint8_t  ar_id    = dut->m_axi_arid;
        uint32_t ar_addr  = dut->m_axi_araddr;
        uint8_t  ar_len   = dut->m_axi_arlen;
        uint8_t  ar_cache = dut->m_axi_arcache;
        uint8_t  ar_user  = dut->m_axi_aruser;
        uint8_t  ar_prot  = dut->m_axi_arprot;
        uint8_t  ar_lock  = dut->m_axi_arlock;

        bool r_fire  = dut->m_axi_rvalid && dut->m_axi_rready;

        bool aw_fire = dut->m_axi_awvalid && dut->m_axi_awready;
        uint8_t  aw_id    = dut->m_axi_awid;
        uint32_t aw_addr  = dut->m_axi_awaddr;
        uint8_t  aw_len   = dut->m_axi_awlen;
        uint8_t  aw_cache = dut->m_axi_awcache;
        uint8_t  aw_user  = dut->m_axi_awuser;
        uint8_t  aw_prot  = dut->m_axi_awprot;
        uint8_t  aw_lock  = dut->m_axi_awlock;

        bool w_fire   = dut->m_axi_wvalid && dut->m_axi_wready;
        uint8_t  w_id = dut->m_axi_wid;
        uint64_t w_da = dut->m_axi_wdata;
        uint8_t  w_st = dut->m_axi_wstrb;
        bool     w_la = dut->m_axi_wlast;

        bool b_fire  = dut->m_axi_bvalid && dut->m_axi_bready;

        // Verify UG585 PS7.S_AXI_ACP AXI3 protocol invariants on every AR/AW/W beat!
        if (ar_fire && (ar_id >= 8 || ar_len != 3 || (ar_addr & 0x1Fu) != 0 || ar_cache != 0xF || ar_user != 1 || ar_prot != 0 || ar_lock != 0))
            acp_violations++;
        if (aw_fire && (aw_id >= 8 || aw_len != 3 || (aw_addr & 0x1Fu) != 0 || aw_cache != 0xF || aw_user != 1 || aw_prot != 0 || aw_lock != 0))
            acp_violations++;
        if (w_fire && wr_active && (w_id != wr_cur.id || w_st != 0xFFu))
            acp_violations++;

        // Commit trace / watchdog
        if (dut->dbg_cm0_v) {
            last_commit_cyc = cyc;
            if (verbose_trace) {
                std::printf("[%8llu] CM0 PC=0x%08x rd=x%02u data=0x%08x\n",
                            (unsigned long long)cyc, dut->dbg_cm0_pc, dut->dbg_cm0_rd, dut->dbg_cm0_data);
            }
            recent_commits.push_back({cyc, dut->dbg_cm0_pc, (uint8_t)dut->dbg_cm0_rd, dut->dbg_cm0_data});
            if (recent_commits.size() > 32) recent_commits.pop_front();
        }
        if (dut->dbg_cm1_v) {
            last_commit_cyc = cyc;
            if (verbose_trace) {
                std::printf("[%8llu] CM1 PC=0x%08x rd=x%02u data=0x%08x\n",
                            (unsigned long long)cyc, dut->dbg_cm1_pc, dut->dbg_cm1_rd, dut->dbg_cm1_data);
            }
            recent_commits.push_back({cyc, dut->dbg_cm1_pc, (uint8_t)dut->dbg_cm1_rd, dut->dbg_cm1_data});
            if (recent_commits.size() > 32) recent_commits.pop_front();
        }

        // MMIO capture (registered outputs from lsu_soc_mshr)
        if (dut->mmio_tx_v) {
            char c = (char)dut->mmio_tx_byte;
            if (!quiet_uart) {
                std::fputc(c, stdout);
                std::fflush(stdout);
            }
        }
        if (dut->mmio_roi_v) {
            if (!roi_seen1 && dut->mmio_roi_val != 0) {
                roi_seen1 = true;
                roi_c0 = dut->mcycle_o;
                roi_i0 = dut->minstret_o;
            } else if (roi_seen1 && !roi_seen2) {
                roi_seen2 = true;
                roi_c1 = dut->mcycle_o;
                roi_i1 = dut->minstret_o;
            }
        }
        if (dut->mmio_exit_v) {
            exited    = true;
            exit_code = dut->mmio_exit_code;
            break;
        }

        // 3. Second half-cycle (T+1.0): clk AND clk_2x rise simultaneously (ph1_2x == 1!)
        tick_half1();

        // 4. Update AXI4 Slave State for Next Cycle
        if (r_fire && r_idx >= 0) {
            rd_q[r_idx].beat++;
            if (rd_q[r_idx].beat > rd_q[r_idx].len) rd_q.erase(rd_q.begin() + r_idx);
        }
        if (ar_fire) {
            AxiReadBurst nb;
            nb.id        = ar_id;
            nb.addr      = ar_addr;
            nb.len       = ar_len;
            nb.beat      = 0;
            uint64_t lat = ddr_lat;
            if (use_l2_pl310) {
                bool hit = l2.access(ar_addr, false, ar_cache, ar_user);
                lat = hit ? l2_lat : ddr_lat;
            }
            nb.ready_cyc = cyc + lat;
            rd_q.push_back(nb);
        }
        if (b_fire && !b_q.empty()) b_q.pop_front();
        if (w_fire && wr_active) {
            mem.write64(wr_cur.addr + (uint32_t)wr_cur.beat * 8u, w_da, w_st);
            wr_cur.beat++;
            if (w_la || wr_cur.beat > wr_cur.len) {
                if (use_l2_pl310) l2.access(wr_cur.addr, true, wr_cur.cache, wr_cur.user);
                b_q.push_back(wr_cur.id);
                wr_active = false;
            }
        }
        if (aw_fire) {
            wr_active    = true;
            wr_cur.id    = aw_id;
            wr_cur.addr  = aw_addr;
            wr_cur.len   = aw_len;
            wr_cur.beat  = 0;
            wr_cur.cache = aw_cache;
            wr_cur.user  = aw_user;
        }

        // Deadlock watchdog (100,000 cycles with no commit after initial cache init)
        if (cyc > 2000 && (cyc - last_commit_cyc) > 100000ULL) {
            std::fprintf(stderr, "\nDEADLOCK DETECTED at cycle %llu (last commit %llu)! Last commits:\n",
                         (unsigned long long)cyc, (unsigned long long)last_commit_cyc);
            for (const auto& cl : recent_commits) {
                std::fprintf(stderr, "  [%8llu] PC=0x%08x rd=x%02u data=0x%08x\n",
                             (unsigned long long)cl.cyc, cl.pc, cl.rd, cl.data);
            }
            break;
        }
    }

    uint64_t tot_cyc  = dut->mcycle_o;
    uint64_t tot_inst = dut->minstret_o;
    double   tot_ipc  = tot_cyc ? ((double)tot_inst / (double)tot_cyc) : 0.0;

    uint64_t ic_tot = (uint64_t)dut->perf_ic_hits + dut->perf_ic_misses;
    uint64_t dc_tot = (uint64_t)dut->perf_dc_hits + dut->perf_dc_misses;
    double ic_hr = ic_tot ? (100.0 * dut->perf_ic_hits / ic_tot) : 0.0;
    double dc_hr = dc_tot ? (100.0 * dut->perf_dc_hits / dc_tot) : 0.0;

    std::printf("\n=== ZynqOoO-LinuxSoC SUMMARY (%s) ===\n", elf_path.c_str());
    std::printf("  entry=0x%08x exited=%d exit_code=%u sim_cyc=%llu\n",
                entry_pc, exited ? 1 : 0, exit_code, (unsigned long long)cyc);
    std::printf("  mcycle=%llu minstret=%llu IPC=%.4f\n",
                (unsigned long long)tot_cyc, (unsigned long long)tot_inst, tot_ipc);
    if (roi_seen1 && roi_seen2) {
        uint64_t rc = roi_c1 - roi_c0;
        uint64_t ri = roi_i1 - roi_i0;
        std::printf("  ROI: cycles=%llu instret=%llu IPC=%.4f\n",
                    (unsigned long long)rc, (unsigned long long)ri, rc ? (double)ri / rc : 0.0);
    }
    std::printf("  L1 I$: hits=%u misses=%u (hit=%.2f%%)\n",
                dut->perf_ic_hits, dut->perf_ic_misses, ic_hr);
    std::printf("  L1 D$: hits=%u misses=%u coalesces=%u writebacks=%u prefetches=%u (hit=%.2f%%)\n",
                dut->perf_dc_hits, dut->perf_dc_misses, dut->perf_dc_coalesces,
                dut->perf_dc_writebacks, dut->perf_dc_prefetches, dc_hr);
    std::printf("  Sv32 : ITLB hits=%u misses=%u | DTLB hits=%u misses=%u\n",
                dut->perf_itlb_hits, dut->perf_itlb_misses, dut->perf_dtlb_hits, dut->perf_dtlb_misses);
    if (use_l2_pl310) {
        uint64_t l2_tot = l2.rd_hits + l2.rd_misses + l2.wr_hits + l2.wr_misses;
        uint64_t l2_hit = l2.rd_hits + l2.wr_hits;
        double   l2_hr  = l2_tot ? (100.0 * (double)l2_hit / (double)l2_tot) : 0.0;
        std::printf("  PL310: 512KB 8-way ACP L2 (l2_lat=%llu, ddr_lat=%llu) | rd=%llu/%llu wr=%llu/%llu wb=%llu (hit=%.2f%%) acp_err=%llu\n",
                    (unsigned long long)l2_lat, (unsigned long long)ddr_lat,
                    (unsigned long long)l2.rd_hits, (unsigned long long)(l2.rd_hits + l2.rd_misses),
                    (unsigned long long)l2.wr_hits, (unsigned long long)(l2.wr_hits + l2.wr_misses),
                    (unsigned long long)l2.evict_wb, l2_hr, (unsigned long long)acp_violations);
    } else if (acp_violations) {
        std::printf("  ACP  : ERROR acp_violations=%llu\n", (unsigned long long)acp_violations);
    }

    delete dut;
    return (exited && exit_code == 0 && acp_violations == 0) ? 0 : 1;
}
