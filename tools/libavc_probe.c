/*
 * libavc_probe - decode an H.264 Annex-B stream with AOSP libavc
 * (the decoder Android uses, NEON assembly enabled) and report every
 * output frame.
 *
 *   libavc_probe <file>
 *
 * Prints the picture size, stride, plane pointers and a checksum of the
 * luma plane for each frame, plus the total decode time.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <signal.h>
#include <ucontext.h>
#include <unistd.h>

#include "ih264_typedefs.h"
#include "iv.h"
#include "ivd.h"
#include "ih264d.h"

static void onFault(int sig, siginfo_t *si, void *uc) {
    ucontext_t *u = (ucontext_t *)uc;
    unsigned *g = u->uc_mcontext.cpu.gpr;
    char buf[256];
    int n = snprintf(buf, sizeof(buf),
                     "FAULT sig=%d addr=%p pc=%08x lr=%08x sp=%08x\n",
                     sig, si->si_addr, g[15], g[14], g[13]);
    write(2, buf, n);
    for (int i = 0; i < 16; i += 4) {
        n = snprintf(buf, sizeof(buf), "  r%d=%08x r%d=%08x r%d=%08x r%d=%08x\n",
                     i, g[i], i+1, g[i+1], i+2, g[i+2], i+3, g[i+3]);
        write(2, buf, n);
    }
    _exit(139);
}

/* libavc asks the application for aligned memory. */
static void *aligned_alloc_cb(void *ctxt, WORD32 alignment, WORD32 size) {
    (void)ctxt;
    void *raw = malloc((size_t)size + (size_t)alignment + sizeof(void *));
    if (raw == NULL) return NULL;
    uintptr_t p = (uintptr_t)raw + sizeof(void *);
    p = (p + (uintptr_t)alignment - 1) & ~((uintptr_t)alignment - 1);
    ((void **)p)[-1] = raw;
    return (void *)p;
}

static void aligned_free_cb(void *ctxt, void *ptr) {
    (void)ctxt;
    if (ptr == NULL) return;
    free(((void **)ptr)[-1]);
}

static unsigned char *read_file(const char *path, long *size_out) {
    FILE *f = fopen(path, "rb");
    if (f == NULL) return NULL;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    unsigned char *buf = (unsigned char *)malloc((size_t)n);
    if (buf == NULL) { fclose(f); return NULL; }
    if (fread(buf, 1, (size_t)n, f) != (size_t)n) { fclose(f); free(buf); return NULL; }
    fclose(f);
    *size_out = n;
    return buf;
}

static int set_mode(iv_obj_t *dec, IVD_VIDEO_DECODE_MODE_T mode) {
    ih264d_ctl_set_config_ip_t ctl_ip;
    ih264d_ctl_set_config_op_t ctl_op;
    memset(&ctl_ip, 0, sizeof(ctl_ip));
    memset(&ctl_op, 0, sizeof(ctl_op));

    ctl_ip.s_ivd_ctl_set_config_ip_t.u4_disp_wd = 0;
    ctl_ip.s_ivd_ctl_set_config_ip_t.e_frm_skip_mode = IVD_SKIP_NONE;
    ctl_ip.s_ivd_ctl_set_config_ip_t.e_frm_out_mode = IVD_DISPLAY_FRAME_OUT;
    ctl_ip.s_ivd_ctl_set_config_ip_t.e_vid_dec_mode = mode;
    ctl_ip.s_ivd_ctl_set_config_ip_t.e_cmd = IVD_CMD_VIDEO_CTL;
    ctl_ip.s_ivd_ctl_set_config_ip_t.e_sub_cmd = IVD_CMD_CTL_SETPARAMS;
    ctl_ip.s_ivd_ctl_set_config_ip_t.u4_size = sizeof(ih264d_ctl_set_config_ip_t);
    ctl_op.s_ivd_ctl_set_config_op_t.u4_size = sizeof(ih264d_ctl_set_config_op_t);

    IV_API_CALL_STATUS_T ret =
        ih264d_api_function(dec, (void *)&ctl_ip, (void *)&ctl_op);
    if (ret != IV_SUCCESS) {
        printf("set_config(mode=%d) failed ret=%d err=0x%x\n", mode, ret,
               ctl_op.s_ivd_ctl_set_config_op_t.u4_error_code);
        return -1;
    }
    return 0;
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_sigaction = onFault;
    sa.sa_flags = SA_SIGINFO;
    sigaction(SIGSEGV, &sa, NULL);
    sigaction(SIGBUS, &sa, NULL);
    sigaction(SIGILL, &sa, NULL);

    const char *path = (argc > 1) ? argv[1] : "/map/video.h264";

    long size = 0;
    unsigned char *data = read_file(path, &size);
    if (data == NULL) {
        printf("cannot read %s\n", path);
        return 1;
    }
    printf("input %s size=%ld\n", path, size);

    ih264d_create_ip_t create_ip;
    ih264d_create_op_t create_op;
    memset(&create_ip, 0, sizeof(create_ip));
    memset(&create_op, 0, sizeof(create_op));

    create_ip.s_ivd_create_ip_t.e_cmd = IVD_CMD_CREATE;
    create_ip.s_ivd_create_ip_t.u4_share_disp_buf = 0;
    create_ip.s_ivd_create_ip_t.e_output_format = IV_YUV_420P;
    create_ip.s_ivd_create_ip_t.pf_aligned_alloc = aligned_alloc_cb;
    create_ip.s_ivd_create_ip_t.pf_aligned_free = aligned_free_cb;
    create_ip.s_ivd_create_ip_t.pv_mem_ctxt = NULL;
    create_ip.s_ivd_create_ip_t.u4_size = sizeof(ih264d_create_ip_t);
    create_op.s_ivd_create_op_t.u4_size = sizeof(ih264d_create_op_t);

    IV_API_CALL_STATUS_T ret =
        ih264d_api_function(NULL, (void *)&create_ip, (void *)&create_op);
    if (ret != IV_SUCCESS) {
        printf("create failed ret=%d err=0x%x\n", ret,
               create_op.s_ivd_create_op_t.u4_error_code);
        return 1;
    }

    iv_obj_t *dec = (iv_obj_t *)create_op.s_ivd_create_op_t.pv_handle;
    dec->pv_fxns = (void *)ih264d_api_function;
    dec->u4_size = sizeof(iv_obj_t);
    printf("decoder created handle=%p\n", (void *)dec);

    /* Optional row-level parallelism across both Cortex-A15 cores. */
    {
        const char *cs = getenv("CORES");
        int cores = (cs != NULL) ? atoi(cs) : 1;
        if (cores > 1) {
            ih264d_ctl_set_num_cores_ip_t ip;
            ih264d_ctl_set_num_cores_op_t op;
            memset(&ip, 0, sizeof(ip));
            memset(&op, 0, sizeof(op));
            ip.e_cmd = IVD_CMD_VIDEO_CTL;
            ip.e_sub_cmd =
                (IVD_CONTROL_API_COMMAND_TYPE_T)IH264D_CMD_CTL_SET_NUM_CORES;
            ip.u4_num_cores = (UWORD32)cores;
            ip.u4_size = sizeof(ip);
            op.u4_size = sizeof(op);
            ret = ih264d_api_function(dec, (void *)&ip, (void *)&op);
            printf("set_num_cores(%d) ret=%d err=0x%x\n", cores, ret,
                   op.u4_error_code);
        }
    }

    /* Pass 1: header decode so the decoder knows the picture size. */
    if (set_mode(dec, IVD_DECODE_HEADER) != 0) return 1;
    {
        ih264d_video_decode_ip_t dec_ip;
        ih264d_video_decode_op_t dec_op;
        memset(&dec_ip, 0, sizeof(dec_ip));
        memset(&dec_op, 0, sizeof(dec_op));

        dec_ip.s_ivd_video_decode_ip_t.e_cmd = IVD_CMD_VIDEO_DECODE;
        dec_ip.s_ivd_video_decode_ip_t.u4_ts = 0;
        dec_ip.s_ivd_video_decode_ip_t.pv_stream_buffer = data;
        dec_ip.s_ivd_video_decode_ip_t.u4_num_Bytes = (UWORD32)size;
        dec_ip.s_ivd_video_decode_ip_t.u4_size = sizeof(ih264d_video_decode_ip_t);
        dec_op.s_ivd_video_decode_op_t.u4_size = sizeof(ih264d_video_decode_op_t);

        ret = ih264d_api_function(dec, (void *)&dec_ip, (void *)&dec_op);
        printf("header decode ret=%d err=0x%x wd=%u ht=%u consumed=%u\n", ret,
               dec_op.s_ivd_video_decode_op_t.u4_error_code,
               dec_op.s_ivd_video_decode_op_t.u4_pic_wd,
               dec_op.s_ivd_video_decode_op_t.u4_pic_ht,
               dec_op.s_ivd_video_decode_op_t.u4_num_bytes_consumed);
    }

    /* Ask the decoder how big the output planes must be. */
    UWORD32 min_out[3] = {0, 0, 0};
    UWORD32 num_out = 3;
    {
        ih264d_ctl_getbufinfo_ip_t ip;
        ih264d_ctl_getbufinfo_op_t op;
        memset(&ip, 0, sizeof(ip));
        memset(&op, 0, sizeof(op));

        ip.s_ivd_ctl_getbufinfo_ip_t.e_cmd = IVD_CMD_VIDEO_CTL;
        ip.s_ivd_ctl_getbufinfo_ip_t.e_sub_cmd = IVD_CMD_CTL_GETBUFINFO;
        ip.s_ivd_ctl_getbufinfo_ip_t.u4_size = sizeof(ih264d_ctl_getbufinfo_ip_t);
        op.s_ivd_ctl_getbufinfo_op_t.u4_size = sizeof(ih264d_ctl_getbufinfo_op_t);

        ret = ih264d_api_function(dec, (void *)&ip, (void *)&op);
        if (ret != IV_SUCCESS) {
            printf("getbufinfo failed ret=%d err=0x%x\n", ret,
                   op.s_ivd_ctl_getbufinfo_op_t.u4_error_code);
            return 1;
        }
        num_out = op.s_ivd_ctl_getbufinfo_op_t.u4_min_num_out_bufs;
        for (int i = 0; i < 3 && i < (int)num_out; i++)
            min_out[i] = op.s_ivd_ctl_getbufinfo_op_t.u4_min_out_buf_size[i];
        printf("getbufinfo num_out=%u sizes=%u/%u/%u\n", num_out, min_out[0],
               min_out[1], min_out[2]);
    }

    UWORD8 *out[3] = {NULL, NULL, NULL};
    for (UWORD32 i = 0; i < num_out && i < 3; i++) {
        out[i] = (UWORD8 *)aligned_alloc_cb(NULL, 16, (WORD32)min_out[i]);
        if (out[i] == NULL) {
            printf("out buffer %u alloc failed\n", i);
            return 1;
        }
        memset(out[i], 0, min_out[i]);
    }

    /* Pass 2: real frame decode. */
    if (set_mode(dec, IVD_DECODE_FRAME) != 0) return 1;

    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    long offset = 0;
    int frames = 0;
    int calls = 0;
    while (offset < size) {
        ih264d_video_decode_ip_t dec_ip;
        ih264d_video_decode_op_t dec_op;
        memset(&dec_ip, 0, sizeof(dec_ip));
        memset(&dec_op, 0, sizeof(dec_op));

        dec_ip.s_ivd_video_decode_ip_t.e_cmd = IVD_CMD_VIDEO_DECODE;
        dec_ip.s_ivd_video_decode_ip_t.u4_ts = (UWORD32)frames;
        dec_ip.s_ivd_video_decode_ip_t.pv_stream_buffer = data + offset;
        dec_ip.s_ivd_video_decode_ip_t.u4_num_Bytes = (UWORD32)(size - offset);
        dec_ip.s_ivd_video_decode_ip_t.u4_size = sizeof(ih264d_video_decode_ip_t);
        dec_ip.s_ivd_video_decode_ip_t.s_out_buffer.u4_num_bufs = num_out;
        for (UWORD32 i = 0; i < num_out && i < 3; i++) {
            dec_ip.s_ivd_video_decode_ip_t.s_out_buffer.pu1_bufs[i] = out[i];
            dec_ip.s_ivd_video_decode_ip_t.s_out_buffer.u4_min_out_buf_size[i] = min_out[i];
        }
        dec_op.s_ivd_video_decode_op_t.u4_size = sizeof(ih264d_video_decode_op_t);

        ret = ih264d_api_function(dec, (void *)&dec_ip, (void *)&dec_op);
        calls++;

        UWORD32 consumed = dec_op.s_ivd_video_decode_op_t.u4_num_bytes_consumed;
        UWORD32 err = dec_op.s_ivd_video_decode_op_t.u4_error_code;

        if (dec_op.s_ivd_video_decode_op_t.u4_output_present) {
            iv_yuv_buf_t *b = &dec_op.s_ivd_video_decode_op_t.s_disp_frm_buf;
            frames++;
            unsigned int sum = 0;
            const unsigned char *y = (const unsigned char *)b->pv_y_buf;
            if (y != NULL) {
                for (UWORD32 r = 0; r < b->u4_y_ht; r++) {
                    for (UWORD32 c = 0; c < b->u4_y_wd; c += 7)
                        sum = sum * 31 + y[r * b->u4_y_strd + c];
                }
            }
            printf("frame %d %ux%u y=%p u=%p v=%p ystrd=%u ustrd=%u yht=%u uht=%u sum=%08x\n",
                   frames, b->u4_y_wd, b->u4_y_ht, b->pv_y_buf, b->pv_u_buf,
                   b->pv_v_buf, b->u4_y_strd, b->u4_u_strd, b->u4_y_ht,
                   b->u4_u_ht, sum);
            {
                const char *d = getenv("DUMP_FRAME");
                if (d != NULL && atoi(d) == frames) {
                    char path[64];
                    FILE *o;
                    const unsigned char *yp = (const unsigned char *)b->pv_y_buf;
                    const unsigned char *up = (const unsigned char *)b->pv_u_buf;
                    const unsigned char *vp = (const unsigned char *)b->pv_v_buf;
                    snprintf(path, sizeof(path), "/map/f%d.y", frames);
                    o = fopen(path, "wb");
                    if (o != NULL) {
                        for (UWORD32 r = 0; r < b->u4_y_ht; r++)
                            fwrite(yp + r * b->u4_y_strd, 1, b->u4_y_wd, o);
                        fclose(o);
                    }
                    snprintf(path, sizeof(path), "/map/f%d.u", frames);
                    o = fopen(path, "wb");
                    if (o != NULL) {
                        for (UWORD32 r = 0; r < b->u4_y_ht / 2; r++)
                            fwrite(up + r * b->u4_u_strd, 1, b->u4_y_wd / 2, o);
                        fclose(o);
                    }
                    snprintf(path, sizeof(path), "/map/f%d.v", frames);
                    o = fopen(path, "wb");
                    if (o != NULL) {
                        for (UWORD32 r = 0; r < b->u4_y_ht / 2; r++)
                            fwrite(vp + r * b->u4_u_strd, 1, b->u4_y_wd / 2, o);
                        fclose(o);
                    }
                    printf("dumped f%d .y/.u/.v ystrd=%u ustrd=%u\n", frames,
                           b->u4_y_strd, b->u4_u_strd);
                }
            }
        }

        if (ret != IV_SUCCESS && err != 0) {
            printf("decode call %d ret=%d err=0x%x consumed=%u offset=%ld\n",
                   calls, ret, err, consumed, offset);
        }

        if (consumed == 0) {
            printf("no progress at offset %ld (err=0x%x)\n", offset, err);
            break;
        }
        offset += consumed;
    }

    clock_gettime(CLOCK_MONOTONIC, &t1);
    double ms = (t1.tv_sec - t0.tv_sec) * 1000.0 +
                (t1.tv_nsec - t0.tv_nsec) / 1000000.0;
    printf("decoded %d frames in %d calls, %.1f ms total, %.2f ms/frame\n",
           frames, calls, ms, frames ? ms / frames : 0.0);

    free(data);
    return frames > 0 ? 0 : 1;
}