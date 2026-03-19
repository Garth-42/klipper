// Stewart platform (hexapod) stepper kinematics
//
// Copyright (C) 2025  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <math.h> // sqrt
#include <stddef.h> // offsetof
#include <stdlib.h> // malloc
#include <string.h> // memset
#include "compiler.h" // __visible
#include "itersolve.h" // struct stepper_kinematics
#include "trapq.h" // move_get_coord

struct stewart_stepper {
    struct stepper_kinematics sk;
    struct coord anchor;
};

static double
stewart_stepper_calc_position(struct stepper_kinematics *sk, struct move *m
                              , double move_time)
{
    struct stewart_stepper *ss = container_of(sk, struct stewart_stepper, sk);
    struct coord c = move_get_coord(m, move_time);
    double dx = ss->anchor.x - c.x, dy = ss->anchor.y - c.y;
    double dz = ss->anchor.z - c.z;
    return sqrt(dx*dx + dy*dy + dz*dz);
}

struct stepper_kinematics * __visible
stewart_stepper_alloc(double anchor_x, double anchor_y, double anchor_z)
{
    struct stewart_stepper *ss = malloc(sizeof(*ss));
    memset(ss, 0, sizeof(*ss));
    ss->anchor.x = anchor_x;
    ss->anchor.y = anchor_y;
    ss->anchor.z = anchor_z;
    ss->sk.calc_position_cb = stewart_stepper_calc_position;
    ss->sk.active_flags = AF_X | AF_Y | AF_Z;
    return &ss->sk;
}
