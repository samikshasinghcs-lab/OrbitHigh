/**
 * @file orbit_vault_resmgr.cpp
 * @brief Custom QNX 8.0 Resource Manager exposing /dev/orbit_vault.
 *
 * Architectural Role:
 *  - Uses QNX's native resource manager framework (dispatch_create,
 *    resmgr_attach, message_attach) to register /dev/orbit_vault in the
 *    OS device namespace.
 *  - Accepts binary VaultAuditRecord packets via POSIX write() from safety_gov.
 *  - Chains every decision into a non-cryptographic rolling 64-bit checksum
 *    chain (each record's hash commits to the previous hash + payload) for basic accidental-change diagnostics only; it is not cryptographic or tamper-proof.
 *  - Serves human-readable and JSON telemetry snapshots on POSIX read()
 *    (e.g. `cat /dev/orbit_vault`), making live inspection trivial.
 */

#include "orbitguard_ipc.h"

#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/neutrino.h>
#include <sys/resmgr.h>
#include <unistd.h>

using namespace orbitguard;

namespace {

volatile sig_atomic_t g_running = 1;

void signal_handler(int) {
    g_running = 0;
}

struct ChainedAuditEntry {
    VaultAuditRecord record;
    uint64_t         prev_hash;
    uint64_t         entry_hash;
};

constexpr size_t MAX_RING_ENTRIES = 128;

std::mutex                    g_vault_mutex;
std::deque<ChainedAuditEntry> g_ring_buffer;
uint64_t                      g_chain_head_hash = 0xCBF29CE484222325ULL; // FNV-1a offset basis
uint64_t                      g_total_records   = 0;

/**
 * @brief Computes a deterministic 64-bit FNV-1a hash chaining previous digest
 *        with the new audit record bytes.
 */
uint64_t compute_chained_hash(uint64_t prev_hash, const VaultAuditRecord& rec) {
    uint64_t hash = prev_hash ^ 0x9E3779B97F4A7C15ULL;
    const auto* bytes = reinterpret_cast<const uint8_t*>(&rec);
    for (size_t i = 0; i < sizeof(VaultAuditRecord); ++i) {
        hash ^= static_cast<uint64_t>(bytes[i]);
        hash *= 0x100000001B3ULL;
    }
    return hash;
}

const char* verdict_name(GovernorVerdict v) {
    switch (v) {
        case GovernorVerdict::NOMINAL_COAST: return "COAST";
        case GovernorVerdict::ACCEPTED:      return "ACCEPTED";
        case GovernorVerdict::CLAMPED:       return "CLAMPED";
        case GovernorVerdict::REJECTED:      return "REJECTED";
        case GovernorVerdict::SAFE_HOLD:     return "SAFE_HOLD";
        default:                             return "UNKNOWN";
    }
}

std::string render_vault_report() {
    std::lock_guard<std::mutex> lock(g_vault_mutex);

    char header[512];
    std::snprintf(
        header,
        sizeof(header),
        "=== ORBITGUARD-QNX IN-MEMORY AUDIT VIEW (/dev/orbit_vault) ===\n"
        "Records Received      : %llu\n"
        "Rolling Checksum     : 0x%016llX (FNV-1a; non-cryptographic)\n"
        "Buffered Entries     : %zu\n"
        "--------------------------------------------------------------------------------\n"
        "SEQ      | VERDICT    | FLAGS  | MISS(m) | dV(m/s) | AI_LAT(us) | GOV(ns) | CHECKSUM\n"
        "--------------------------------------------------------------------------------\n",
        static_cast<unsigned long long>(g_total_records),
        static_cast<unsigned long long>(g_chain_head_hash),
        g_ring_buffer.size());

    std::string out(header);
    const size_t show_count = std::min<size_t>(g_ring_buffer.size(), 20);
    const size_t start_idx  = g_ring_buffer.size() - show_count;

    for (size_t i = start_idx; i < g_ring_buffer.size(); ++i) {
        const auto& e = g_ring_buffer[i];
        char line[256];
        std::snprintf(
            line,
            sizeof(line),
            "%-8llu | %-10s | 0x%04X | %7.1f | %7.2f | %10.1f | %7llu | %016llX\n",
            static_cast<unsigned long long>(e.record.sequence_id),
            verdict_name(e.record.verdict),
            e.record.reason_flags,
            e.record.raw_miss_distance_m,
            e.record.enforced_dv_mag_mps,
            static_cast<double>(e.record.planner_latency_ns) / 1000.0,
            static_cast<unsigned long long>(e.record.governor_eval_ns),
            static_cast<unsigned long long>(e.entry_hash));
        out += line;
    }

    return out;
}

/**
 * @brief QNX Resource Manager I/O write handler: appends bounded in-memory audit records.
 */
int io_write_handler(resmgr_context_t* ctp, io_write_t* msg, RESMGR_OCB_T* ocb) {
    int status = iofunc_write_verify(ctp, msg, ocb, nullptr);
    if (status != EOK) {
        return status;
    }

    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) {
        return ENOSYS;
    }

    const size_t nbytes = msg->i.nbytes;
    if (nbytes != sizeof(VaultAuditRecord)) {
        _IO_SET_WRITE_NBYTES(ctp, 0);
        return EINVAL;
    }

    VaultAuditRecord rec {};
    const int copied = resmgr_msgread(ctp, &rec, sizeof(rec), sizeof(msg->i));
    if (copied == -1) return errno;
    if (copied != static_cast<int>(sizeof(rec))) return EIO;

    {
        std::lock_guard<std::mutex> lock(g_vault_mutex);
        const uint64_t new_hash = compute_chained_hash(g_chain_head_hash, rec);
        ChainedAuditEntry entry {rec, g_chain_head_hash, new_hash};
        g_chain_head_hash = new_hash;
        g_total_records++;

        if (g_ring_buffer.size() >= MAX_RING_ENTRIES) {
            g_ring_buffer.pop_front();
        }
        g_ring_buffer.push_back(entry);
    }

    _IO_SET_WRITE_NBYTES(ctp, sizeof(VaultAuditRecord));
    return EOK;
}

/**
 * @brief QNX Resource Manager I/O read handler: streams the current in-memory audit view.
 */
int io_read_handler(resmgr_context_t* ctp, io_read_t* msg, RESMGR_OCB_T* ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, nullptr);
    if (status != EOK) {
        return status;
    }

    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) {
        return ENOSYS;
    }

    std::string report = render_vault_report();
    const off_t offset = ocb->offset;

    if (offset < 0) return EINVAL;
    if (offset >= static_cast<off_t>(report.size())) {
        _IO_SET_READ_NBYTES(ctp, 0);
        return EOK;
    }

    const size_t remaining = report.size() - static_cast<size_t>(offset);
    const size_t to_send   = std::min<size_t>(remaining, msg->i.nbytes);

    MsgReply(ctp->rcvid, static_cast<int>(to_send), report.data() + offset, to_send);
    ocb->offset += static_cast<off_t>(to_send);

    return _RESMGR_NOREPLY;
}

} // namespace

int main() {
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    dispatch_t* dpp = dispatch_create();
    if (!dpp) {
        std::perror("[orbit_vault] Fatal: dispatch_create failed");
        return EXIT_FAILURE;
    }

    resmgr_attr_t resmgr_attr {};
    resmgr_attr.nparts_max   = 1;
    resmgr_attr.msg_max_size = 2048;

    resmgr_connect_funcs_t connect_funcs {};
    resmgr_io_funcs_t      io_funcs {};
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs,
                     _RESMGR_IO_NFUNCS, &io_funcs);

    io_funcs.read  = io_read_handler;
    io_funcs.write = io_write_handler;

    iofunc_attr_t io_attr {};
    iofunc_attr_init(&io_attr, S_IFCHR | 0666, nullptr, nullptr);

    const int id = resmgr_attach(dpp,
                                 &resmgr_attr,
                                 DEVICE_ORBIT_VAULT,
                                 _FTYPE_ANY,
                                 0,
                                 &connect_funcs,
                                 &io_funcs,
                                 &io_attr);
    if (id == -1) {
        std::perror("[orbit_vault] Fatal: resmgr_attach(/dev/orbit_vault) failed");
        dispatch_destroy(dpp);
        return EXIT_FAILURE;
    }

    dispatch_context_t* ctp = dispatch_context_alloc(dpp);
    if (!ctp) {
        std::perror("[orbit_vault] Fatal: dispatch_context_alloc failed");
        resmgr_detach(dpp, id, 0);
        dispatch_destroy(dpp);
        return EXIT_FAILURE;
    }

    std::printf("[orbit_vault] QNX 8.0 Resource Manager mounted at %s\n", DEVICE_ORBIT_VAULT);
    std::printf("[orbit_vault] Run `cat %s` to inspect the bounded in-memory audit view.\n",
                DEVICE_ORBIT_VAULT);
    std::fflush(stdout);

    while (g_running) {
        ctp = dispatch_block(ctp);
        if (!ctp) {
            if (g_running) {
                std::perror("[orbit_vault] dispatch_block error");
            }
            break;
        }
        dispatch_handler(ctp);
    }

    dispatch_context_free(ctp);
    resmgr_detach(dpp, id, 0);
    dispatch_destroy(dpp);
    std::printf("[orbit_vault] Unmounted %s cleanly.\n", DEVICE_ORBIT_VAULT);
    return EXIT_SUCCESS;
}