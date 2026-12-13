// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <sys/mount.h>
#include "GaokunNvmeMedia.h"

struct node_list {
    GaokunMediaNode *nodes;
    unsigned count;
};

static int match_mount(mount_t mp, void *arg) {
    struct node_list *list = arg;
    struct vfsstatfs *fs = vfs_statfs(mp);
    if (!fs || strncmp(fs->f_mntfromname, "/dev/", 5)) return VFS_RETURNED;
    for (unsigned i = 0; i < list->count; ++i) {
        GaokunMediaNode *n = &list->nodes[i];
        if (n->name[0] && !strcmp(n->name, fs->f_mntfromname + 5))
            strlcpy(n->mounted, fs->f_fstypename, sizeof(n->mounted));
    }
    return VFS_RETURNED;
}

void gaokun_nvme_check_nodes(GaokunMediaNode *nodes, unsigned count) {
    struct node_list list = { nodes, count };
    for (unsigned i = 0; i < count; ++i) {
        if (!nodes[i].name[0]) continue;
        char path[40];
        snprintf(path, sizeof(path), "/dev/%s", nodes[i].name);
        vnode_t vp = NULLVP;
        if (!vnode_lookup(path, VNODE_LOOKUP_NOFOLLOW, &vp, vfs_context_kernel())) {
            nodes[i].node = vnode_vtype(vp) == VBLK;
            vnode_put(vp);
        }
    }
    (void)vfs_iterate(0, match_mount, &list);
}
