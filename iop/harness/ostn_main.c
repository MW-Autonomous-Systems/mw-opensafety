/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 MW Autonomous Systems (MW-AS)
 *
 * ostn_main.c: entry of the harness node `ostn`, one node of our own openSAFETY stack (DEVICE or
 * CONTROLLER build, chosen at compile time) on a UDP loopback socket and a scripted clock. Options:
 *   --bind PORT  --peer K:PORT  --idx K  --trace FILE  --set key=value (see ostn_cfg.c)
 * Then it reads commands from stdin (ostn_cmd.c). Test tool only.
 */
#include <stdio.h>

#include "ostn.h"
#include "udp_seam.h"

int main(int argc, char **argv)
{
    ostn_args_t a;
    FILE *tr = NULL;

    if (ostn_parse(argc, argv, &a) != 0) {
        (void)fprintf(stderr, "usage: ostn --bind PORT [--peer K:PORT] [--idx K] [--trace F] "
                              "[--set key=value]...\n");
        return 2;
    }
    if (a.trace_path != NULL) {
        tr = fopen(a.trace_path, "w");
        udp_seam_set_trace(tr);
    }
    ostn_build_flash(&a);
    {
        int r = ostn_command_loop(&a);

        if (tr != NULL) {
            (void)fclose(tr);
        }
        return r;
    }
}
