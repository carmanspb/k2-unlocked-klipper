// Regression for physical DIR tracking during address discovery.
// Copyright (C) 2026  219259732+carmanspb@users.noreply.github.com
// <219259732+carmanspb@users.noreply.github.com>
// This file may be distributed under the terms of the GNU GPLv3 license.
#include <assert.h>
#include <stdarg.h>
#include "stepcompress.c"

// Capture direction commands while running the real step compressor.
static int commanded_dir;
struct queue_message *
message_alloc_and_encode(uint32_t *data, int len)
{
    if (len == 3)
        commanded_dir = data[2];
    return calloc(1, sizeof(struct queue_message));
}

void
errorf(const char *fmt, ...)
{
    abort();
}

static void
move(struct stepcompress *sc, int dir, double when)
{
    assert(!stepcompress_append(sc, dir, when, 0.));
    assert(!stepcompress_commit(sc));
    assert(!stepcompress_flush(sc, UINT64_MAX));
    assert(stepcompress_get_last_dir_level(sc) == commanded_dir);
}

int
main(void)
{
    struct list_head messages;
    list_init(&messages);
    struct stepcompress *sc = stepcompress_alloc(&messages);
    stepcompress_fill(sc, 1, 25, 1, 2);
    stepcompress_set_time(sc, 0., 1000000.);
    assert(stepcompress_get_last_dir_level(sc) == 0);
    move(sc, 1, 1.);
    assert(stepcompress_get_last_dir_level(sc) == 1);
    stepcompress_set_invert_sdir(sc, 1);
    // Changing host inversion does not change a physical pin.
    assert(stepcompress_get_last_dir_level(sc) == 1);
    move(sc, 1, 2.);
    assert(stepcompress_get_last_dir_level(sc) == 0);
    move(sc, 0, 3.);
    assert(stepcompress_get_last_dir_level(sc) == 1);
    assert(!stepcompress_reset(sc, 0));
    assert(stepcompress_get_last_dir_level(sc) == 0);
    move(sc, 0, 4.);
    assert(stepcompress_get_last_dir_level(sc) == 1);
    stepcompress_free(sc);
    while (!list_empty(&messages)) {
        struct queue_message *qm = list_first_entry(
            &messages, struct queue_message, node);
        list_del(&qm->node);
        free(qm);
    }
    return 0;
}
