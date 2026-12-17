// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include "tune/param.hpp"

#if defined(__GNUC__)
#define RM_TUNE_SECTION \
    __attribute__((used, section("rm_tune_params"), aligned(4)))
#else
#define RM_TUNE_SECTION
#endif

#define RM_TUNE_JOIN2(a, b) a##b
#define RM_TUNE_JOIN(a, b) RM_TUNE_JOIN2(a, b)
#define RM_TUNE_UNIQUE(prefix) RM_TUNE_JOIN(prefix, __COUNTER__)

// Place these immediately beside the actual module variable definition.
// No central registry and no xxx_tune.cpp are required.
#define TUNE_BIND_F32(GROUP, NAME, VAR, MINV, MAXV, STEP, POLICY)              \
    namespace {                                                                \
    const ::tune::ParamDescriptor RM_TUNE_UNIQUE(_tune_p_) RM_TUNE_SECTION =  \
        ::tune::F32(::tune::StableId(GROUP, NAME), GROUP, NAME, "", &(VAR),   \
                    (VAR), MINV, MAXV, STEP, POLICY);                          \
    }

#define TUNE_BIND_F32_UNIT(GROUP, NAME, VAR, UNIT, MINV, MAXV, STEP, POLICY)  \
    namespace {                                                                \
    const ::tune::ParamDescriptor RM_TUNE_UNIQUE(_tune_p_) RM_TUNE_SECTION =  \
        ::tune::F32(::tune::StableId(GROUP, NAME), GROUP, NAME, UNIT, &(VAR), \
                    (VAR), MINV, MAXV, STEP, POLICY);                          \
    }

#define TUNE_BIND_F32_SAFE(GROUP, NAME, VAR, UNIT, MINV, MAXV, STEP,         \
                           MAXSTEP, POLICY)                                    \
    namespace {                                                                \
    const ::tune::ParamDescriptor RM_TUNE_UNIQUE(_tune_p_) RM_TUNE_SECTION =  \
        ::tune::F32(::tune::StableId(GROUP, NAME), GROUP, NAME, UNIT, &(VAR), \
                    (VAR), MINV, MAXV, STEP, POLICY, MAXSTEP);                 \
    }

#define TUNE_BIND_I32(GROUP, NAME, VAR, MINV, MAXV, STEP, POLICY)             \
    namespace {                                                                \
    const ::tune::ParamDescriptor RM_TUNE_UNIQUE(_tune_p_) RM_TUNE_SECTION =  \
        ::tune::I32(::tune::StableId(GROUP, NAME), GROUP, NAME, "", &(VAR),   \
                    (VAR), MINV, MAXV, STEP, POLICY);                          \
    }

#define TUNE_BIND_U32(GROUP, NAME, VAR, MINV, MAXV, STEP, POLICY)             \
    namespace {                                                                \
    const ::tune::ParamDescriptor RM_TUNE_UNIQUE(_tune_p_) RM_TUNE_SECTION =  \
        ::tune::U32(::tune::StableId(GROUP, NAME), GROUP, NAME, "", &(VAR),   \
                    (VAR), MINV, MAXV, STEP, POLICY);                          \
    }

#define TUNE_BIND_BOOL(GROUP, NAME, VAR, POLICY)                               \
    namespace {                                                                \
    const ::tune::ParamDescriptor RM_TUNE_UNIQUE(_tune_p_) RM_TUNE_SECTION =  \
        ::tune::Bool(::tune::StableId(GROUP, NAME), GROUP, NAME, &(VAR),       \
                     (VAR), POLICY);                                            \
    }

// Apply callbacks must stay lightweight. On a real vehicle they should
// normally set a pending flag; the owning control task applies the change in
// its own context rather than reconfiguring motors inside the Tune task.
#define TUNE_BIND_F32_APPLY(GROUP, NAME, VAR, UNIT, MINV, MAXV, STEP, POLICY, \
                            APPLY, CTX)                                         \
    namespace {                                                                \
    const ::tune::ParamDescriptor RM_TUNE_UNIQUE(_tune_p_) RM_TUNE_SECTION =  \
        ::tune::F32(::tune::StableId(GROUP, NAME), GROUP, NAME, UNIT, &(VAR), \
                    (VAR), MINV, MAXV, STEP, POLICY, 0.0f, APPLY, CTX);         \
    }

#define TUNE_BIND_F32_SAFE_APPLY(GROUP, NAME, VAR, UNIT, MINV, MAXV, STEP,   \
                                 MAXSTEP, POLICY, APPLY, CTX)                  \
    namespace {                                                                \
    const ::tune::ParamDescriptor RM_TUNE_UNIQUE(_tune_p_) RM_TUNE_SECTION =  \
        ::tune::F32(::tune::StableId(GROUP, NAME), GROUP, NAME, UNIT, &(VAR), \
                    (VAR), MINV, MAXV, STEP, POLICY, MAXSTEP, APPLY, CTX);     \
    }

#define TUNE_BIND_BOOL_APPLY(GROUP, NAME, VAR, POLICY, APPLY, CTX)            \
    namespace {                                                                \
    const ::tune::ParamDescriptor RM_TUNE_UNIQUE(_tune_p_) RM_TUNE_SECTION =  \
        ::tune::Bool(::tune::StableId(GROUP, NAME), GROUP, NAME, &(VAR),       \
                     (VAR), POLICY, APPLY, CTX);                                \
    }
