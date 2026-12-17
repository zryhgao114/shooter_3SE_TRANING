// SPDX-FileCopyrightText: 2026 zzy
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include "rm_studio/watch.hpp"

#if RM_STUDIO_ENABLE && RM_STUDIO_WATCH_ENABLE

#if defined(__GNUC__)
#define RM_STUDIO_WATCH_SECTION \
    __attribute__((used, section("rm_studio_watch"), aligned(4)))
#else
#define RM_STUDIO_WATCH_SECTION
#endif

#define RM_STUDIO_JOIN2(a, b) a##b
#define RM_STUDIO_JOIN(a, b) RM_STUDIO_JOIN2(a, b)
#define RM_STUDIO_UNIQUE(prefix) RM_STUDIO_JOIN(prefix, __COUNTER__)

#define RM_WATCH_BIND_TYPED(GROUP, NAME, VAR, UNIT, TYPE, REC_HZ, MAX_HZ)      \
    namespace {                                                               \
    const ::rm_studio::WatchDescriptor RM_STUDIO_UNIQUE(_rmwatch_)            \
        RM_STUDIO_WATCH_SECTION = {                                            \
            ::rm_studio::StableWatchId(GROUP, NAME), GROUP, NAME, UNIT,        \
            &(VAR), TYPE, REC_HZ, MAX_HZ};                                     \
    }

#define RM_WATCH_F32(GROUP, NAME, VAR, UNIT, REC_HZ, MAX_HZ)                  \
    RM_WATCH_BIND_TYPED(GROUP, NAME, VAR, UNIT, ::rm_studio::WatchType::F32,  \
                        REC_HZ, MAX_HZ)
#define RM_WATCH_I32(GROUP, NAME, VAR, UNIT, REC_HZ, MAX_HZ)                  \
    RM_WATCH_BIND_TYPED(GROUP, NAME, VAR, UNIT, ::rm_studio::WatchType::I32,  \
                        REC_HZ, MAX_HZ)
#define RM_WATCH_U32(GROUP, NAME, VAR, UNIT, REC_HZ, MAX_HZ)                  \
    RM_WATCH_BIND_TYPED(GROUP, NAME, VAR, UNIT, ::rm_studio::WatchType::U32,  \
                        REC_HZ, MAX_HZ)
#define RM_WATCH_BOOL(GROUP, NAME, VAR, REC_HZ, MAX_HZ)                       \
    RM_WATCH_BIND_TYPED(GROUP, NAME, VAR, "", ::rm_studio::WatchType::Bool,  \
                        REC_HZ, MAX_HZ)
#define RM_WATCH_I16(GROUP, NAME, VAR, UNIT, REC_HZ, MAX_HZ)                  \
    RM_WATCH_BIND_TYPED(GROUP, NAME, VAR, UNIT, ::rm_studio::WatchType::I16,  \
                        REC_HZ, MAX_HZ)
#define RM_WATCH_U16(GROUP, NAME, VAR, UNIT, REC_HZ, MAX_HZ)                  \
    RM_WATCH_BIND_TYPED(GROUP, NAME, VAR, UNIT, ::rm_studio::WatchType::U16,  \
                        REC_HZ, MAX_HZ)
#define RM_WATCH_I8(GROUP, NAME, VAR, UNIT, REC_HZ, MAX_HZ)                   \
    RM_WATCH_BIND_TYPED(GROUP, NAME, VAR, UNIT, ::rm_studio::WatchType::I8,   \
                        REC_HZ, MAX_HZ)
#define RM_WATCH_U8(GROUP, NAME, VAR, UNIT, REC_HZ, MAX_HZ)                   \
    RM_WATCH_BIND_TYPED(GROUP, NAME, VAR, UNIT, ::rm_studio::WatchType::U8,   \
                        REC_HZ, MAX_HZ)

#else

#define RM_WATCH_F32(...) ((void)0)
#define RM_WATCH_I32(...) ((void)0)
#define RM_WATCH_U32(...) ((void)0)
#define RM_WATCH_BOOL(...) ((void)0)
#define RM_WATCH_I16(...) ((void)0)
#define RM_WATCH_U16(...) ((void)0)
#define RM_WATCH_I8(...) ((void)0)
#define RM_WATCH_U8(...) ((void)0)

#endif
