// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

typedef struct {
    char name[24];
    char mounted[16];
    int node;
} GaokunMediaNode;

#ifdef __cplusplus
extern "C"
#endif
void gaokun_nvme_check_nodes(GaokunMediaNode *nodes, unsigned count);
