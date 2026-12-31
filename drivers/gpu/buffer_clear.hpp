#pragma once

#include <stddef.h>
#include <stdint.h>

namespace pectin::v3d {

// Newly allocated, prepared IOBufferMemoryDescriptor RAM only. The caller
// still cleans the cache and issues the barrier before exposing the buffer.
inline void clear_new_buffer(void *storage, size_t bytes) noexcept {
    auto *p = static_cast<uint8_t *>(storage);
    constexpr size_t line = 64;
    if ((reinterpret_cast<uintptr_t>(p) | bytes) & (line - 1)) {
        for (size_t i = 0; i < bytes; ++i) p[i] = 0;
        return;
    }
    // Constant size keeps the zero stores inline in the freestanding kernel.
    for (size_t i = 0; i < bytes; i += line) {
        auto *dst = __builtin_assume_aligned(p + i, line);
#if __has_builtin(__builtin_memset_inline)
        __builtin_memset_inline(dst, 0, line);
#else
        __builtin_memset(dst, 0, line);
#endif
    }
}

} // namespace pectin::v3d
