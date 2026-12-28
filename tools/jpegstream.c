/* Positional-reader stream/region JPEG probe used by tests and M7 evidence.
 *
 *   jpegstream <in.jpg> <out.rgba> [options]
 * Options: --x X --y Y --w W --h H --outw OW --outh OH --sampling S
 *          --scale-num N --scale-den D --origin-x OX --origin-y OY
 *          --max-working N --max-output N --cancel-bytes N
 *          --session (use persistent session; default one-shot)
 * Dumps tight RGBA8 to out.rgba and prints a one-line JSON stats object.
 * The host reader is positional; it never hands the whole file to the codec.
 */
#include "quirewise/jpeg/jpeg.h"
#include "quirewise/types/status.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

typedef struct Host {
    FILE *file;
    uint64_t total;
    uint64_t bytes;
    uint64_t cancel_at;
    uint64_t reads;
} Host;

static QwStatus host_read(void *user, uint64_t offset, uint8_t *dst,
                          size_t size, size_t *out_read)
{
    Host *h = (Host *)user;
    size_t got;
    *out_read = 0;
    if (h == NULL || h->file == NULL) return QW_STATUS_ERR_IO;
    if (offset > h->total || (uint64_t)size > h->total - offset)
        return QW_STATUS_ERR_IO;
#ifdef _WIN32
    if (_fseeki64(h->file, (int64_t)offset, SEEK_SET) != 0)
        return QW_STATUS_ERR_IO;
#else
    if (fseeko(h->file, (off_t)offset, SEEK_SET) != 0)
        return QW_STATUS_ERR_IO;
#endif
    got = fread(dst, 1, size, h->file);
    h->reads++;
    h->bytes += (uint64_t)got;
    *out_read = got;
    return got == size ? QW_STATUS_OK : QW_STATUS_ERR_IO;
}

static int host_cancel(void *user)
{
    Host *h = (Host *)user;
    return h->cancel_at != 0u && h->bytes >= h->cancel_at ? 1 : 0;
}

static uint64_t host_size(FILE *f)
{
#ifdef _WIN32
    if (_fseeki64(f, 0, SEEK_END) != 0) return 0u;
    return (uint64_t)_ftelli64(f);
#else
    if (fseeko(f, 0, SEEK_END) != 0) return 0u;
    return (uint64_t)ftello(f);
#endif
}

int main(int argc, char **argv)
{
    const char *in_path, *out_path;
    Host host;
    QwJpegStreamOptions opt;
    QwJpegStreamProbe probe;
    QwJpegStreamStats stats;
    QwJpegStreamSession *session = NULL;
    uint8_t *out = NULL;
    size_t out_bytes;
    uint32_t x = 0, y = 0, w = 0, h = 0, ow = 0, oh = 0, sampling = 0;
    uint32_t snum = 1, sden = 1;
    int64_t ox = 0, oy = 0;
    uint64_t max_work = 0, max_out = 0, cancel_bytes = 0;
    int use_session = 0;
    int i;
    QwStatus st;
    FILE *of;
    setvbuf(stderr, NULL, _IONBF, 0);

    if (argc < 3) {
        fprintf(stderr,
            "usage: jpegstream <in.jpg> <out.rgba> [--x N --y N --w N --h N "
            "--outw N --outh N --sampling S --scale-num N --scale-den N "
            "--origin-x N --origin-y N --max-working N --max-output N "
            "--cancel-bytes N --session]\n");
        return 2;
    }
    in_path = argv[1];
    out_path = argv[2];
    for (i = 3; i < argc; ++i) {
        const char *a = argv[i];
        if (i + 1 < argc && strcmp(a, "--x") == 0) x = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--y") == 0) y = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--w") == 0) w = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--h") == 0) h = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--outw") == 0) ow = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--outh") == 0) oh = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--sampling") == 0) sampling = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--scale-num") == 0) snum = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--scale-den") == 0) sden = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--origin-x") == 0) ox = (int64_t)strtoll(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--origin-y") == 0) oy = (int64_t)strtoll(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--max-working") == 0) max_work = (uint64_t)strtoull(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--max-output") == 0) max_out = (uint64_t)strtoull(argv[++i], NULL, 10);
        else if (i + 1 < argc && strcmp(a, "--cancel-bytes") == 0) cancel_bytes = (uint64_t)strtoull(argv[++i], NULL, 10);
        else if (strcmp(a, "--session") == 0) use_session = 1;
        else { fprintf(stderr, "unknown option: %s\n", a); return 2; }
    }
    memset(&host, 0, sizeof(host));
    host.file = fopen(in_path, "rb");
    if (host.file == NULL) { fprintf(stderr, "open failed\n"); return 3; }
    host.total = host_size(host.file);
    host.cancel_at = cancel_bytes;
    memset(&opt, 0, sizeof(opt));
    opt.struct_size = sizeof(opt);
    opt.read_at = host_read;
    opt.user = &host;
    opt.cancel = host_cancel;
    opt.cancel_user = &host;
    opt.total_size = host.total;
    opt.x = x; opt.y = y; opt.width = w; opt.height = h;
    opt.out_width = ow; opt.out_height = oh;
    opt.sampling = sampling;
    opt.scale_num = snum; opt.scale_den = sden;
    opt.scale_origin_x = ox; opt.scale_origin_y = oy;
    opt.max_working_bytes = max_work;
    opt.max_output_bytes = max_out;
    if (ow == 0u) ow = w;
    if (oh == 0u) oh = h;
    if (use_session) {
        st = qwjpeg_stream_session_create(&opt, &session);
        if (st == QW_STATUS_OK) {
            uint64_t index = qwjpeg_stream_session_index_bytes(session);
            fprintf(stderr, "session index_bytes=%llu\n",
                    (unsigned long long)index);
        }
    } else {
        st = QW_STATUS_OK;
    }
    if (st == QW_STATUS_OK) {
        st = qwjpeg_stream_probe(&opt, &probe);
        if (st == QW_STATUS_OK) {
            fprintf(stderr, "probe: supported=%u fallback=%u path=%u "
                    "w=%u h=%u comps=%u color=%u prog=%u restart=%u "
                    "out=%ux%u outbytes=%llu working=%llu rows_est=%llu mcus_est=%llu\n",
                    probe.supported, probe.fallback, probe.path,
                    probe.width, probe.height, probe.components, probe.color,
                    probe.progressive, probe.restart_interval,
                    probe.out_width, probe.out_height,
                    (unsigned long long)probe.output_bytes,
                    (unsigned long long)probe.working_bytes,
                    (unsigned long long)probe.rows_scanned_estimate,
                    (unsigned long long)probe.mcus_scanned_estimate);
        }
    }
    out_bytes = (size_t)ow * (size_t)oh * 4u;
    out = (uint8_t *)malloc(out_bytes ? out_bytes : 1u);
    if (out == NULL) { fclose(host.file); return 4; }
    memset(out, 0x5a, out_bytes);
    memset(&stats, 0, sizeof(stats));
    stats.struct_size = sizeof(stats);
    if (st == QW_STATUS_OK) {
        if (session != NULL)
            st = qwjpeg_stream_session_decode(session, &opt, out, out_bytes,
                                              &stats);
        else
            st = qwjpeg_decode_region_stream(&opt, out, out_bytes, &stats);
    }
    printf("{\"status\":%d,\"bytes_requested\":%llu,\"bytes_read\":%llu,"
           "\"source_rows_scanned\":%llu,\"source_pixels_scanned\":%llu,"
           "\"source_mcus_scanned\":%llu,\"source_blocks_decoded\":%llu,"
           "\"output_pixels\":%llu,\"output_bytes\":%llu,"
           "\"working_bytes\":%llu,\"peak_work_bytes\":%llu,"
           "\"index_bytes\":%llu,\"index_limit_bytes\":%llu,"
           "\"session_fixed_bytes\":%llu,\"path\":%u,\"fallback\":%u,"
           "\"flags\":%u,\"sampling\":%u,\"resumed\":%u,\"checkpoints\":%u,"
           "\"resume_first_row\":%llu,\"out_width\":%u,\"out_height\":%u,"
           "\"read_calls\":%llu}\n",
           (int)st,
           (unsigned long long)stats.bytes_requested,
           (unsigned long long)stats.bytes_read,
           (unsigned long long)stats.source_rows_scanned,
           (unsigned long long)stats.source_pixels_scanned,
           (unsigned long long)stats.source_mcus_scanned,
           (unsigned long long)stats.source_blocks_decoded,
           (unsigned long long)stats.output_pixels,
           (unsigned long long)stats.output_bytes,
           (unsigned long long)stats.working_bytes,
           (unsigned long long)stats.peak_work_bytes,
           (unsigned long long)stats.index_bytes,
           (unsigned long long)stats.index_limit_bytes,
           (unsigned long long)stats.session_fixed_bytes,
           stats.path, stats.fallback, stats.flags, stats.sampling,
           stats.resumed, stats.checkpoints,
           (unsigned long long)stats.resume_first_row, stats.out_width,
           stats.out_height, (unsigned long long)host.reads);
    if (st == QW_STATUS_OK && out_path != NULL && strcmp(out_path, "-") != 0) {
        of = fopen(out_path, "wb");
        if (of == NULL || fwrite(out, 1, out_bytes, of) != out_bytes) {
            if (of != NULL) fclose(of);
            fprintf(stderr, "write failed\n");
            st = QW_STATUS_ERR_IO;
        } else {
            fclose(of);
        }
    }
    if (st == QW_STATUS_OK && stderr != NULL) {
        uint32_t oxx, oyy;
        /* Report the first non-opaque pixel for boundary/transparent checks. */
        for (oyy = 0u; oyy < oh; ++oyy)
            for (oxx = 0u; oxx < ow; ++oxx) {
                const uint8_t *p = out + ((size_t)oyy * ow + oxx) * 4u;
                if (p[3] != 255u) {
                    fprintf(stderr, "transparent at (%u,%u)=%u,%u,%u,%u\n",
                            oxx, oyy, p[0], p[1], p[2], p[3]);
                    oyy = oh;
                    break;
                }
            }
    }
    if (session != NULL) qwjpeg_stream_session_close(session);
    free(out);
    fclose(host.file);
    return st == QW_STATUS_OK ? 0 :
           (st == QW_STATUS_ERR_CANCELLED ? 12 : 4);
}
