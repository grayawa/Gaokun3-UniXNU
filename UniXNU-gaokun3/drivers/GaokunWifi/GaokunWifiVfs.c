// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunWifiVfs.c: BSD VFS firmware file reader for WCN6855 files under /private/var/ngpu/wifi-fw/.

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/fcntl.h>
#include <sys/vnode.h>
#include <sys/uio.h>
#include <sys/errno.h>
#include <libkern/libkern.h>

int gaokun_wifi_vfs_read(const char *path,
                         void *(*alloc_fn)(size_t),
                         void (*free_fn)(void *, size_t),
                         uint8_t **out_data,
                         size_t *out_size) {
    if (!path || !alloc_fn || !free_fn || !out_data || !out_size) {
        return EINVAL;
    }
    *out_data = NULL;
    *out_size = 0;

    vfs_context_t ctx = vfs_context_current();
    vnode_t vp = NULLVP;
    int error = vnode_open(path, FREAD | O_NOFOLLOW, 0, 0, &vp, ctx);
    if (error) {
        return error;
    }

    struct vnode_attr va;
    VATTR_INIT(&va);
    VATTR_WANTED(&va, va_data_size);
    error = vnode_getattr(vp, &va, ctx);
    if (error || !VATTR_IS_SUPPORTED(&va, va_data_size)) {
        vnode_close(vp, FREAD, ctx);
        return error ? error : EIO;
    }

    const uint64_t size = va.va_data_size;
    if (size == 0ULL || size > 32ULL * 1024ULL * 1024ULL) {
        vnode_close(vp, FREAD, ctx);
        return EINVAL;
    }

    uint8_t *buf = (uint8_t *)alloc_fn((size_t)size);
    if (!buf) {
        vnode_close(vp, FREAD, ctx);
        return ENOMEM;
    }

    uint64_t off = 0;
    while (off < size) {
        const uint64_t rem = size - off;
        const int chunk = (rem > (256ULL * 1024ULL)) ? (256 * 1024) : (int)rem;
        int resid = 0;
        error = vn_rdwr(UIO_READ, vp, (caddr_t)(buf + off), chunk, (off_t)off,
                        UIO_SYSSPACE, IO_NOAUTH, vfs_context_ucred(ctx), &resid,
                        vfs_context_proc(ctx));
        if (error || resid) {
            if (!error) error = EIO;
            break;
        }
        off += (uint64_t)chunk;
    }

    vnode_close(vp, FREAD, ctx);
    if (error) {
        free_fn(buf, (size_t)size);
        return error;
    }
    *out_data = buf;
    *out_size = (size_t)size;
    return 0;
}
