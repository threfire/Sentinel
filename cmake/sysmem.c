/**
 * @file sysmem.c
 * @brief GNU Newlib 的 C 库堆和初始化入口。
 * @note 仅由 CMake + GCC 构建使用。
 */

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

extern char _heap_start;
extern char _heap_end;

/* 启动文件直接调用 __libc_init_array，构建时不链接默认 CRT。 */
void _init(void)
{
}

void _fini(void)
{
}

/**
 * @brief 在链接脚本预留的 C 库堆内调整堆顶。
 * @param increment 有符号的字节增量。
 * @return 成功时返回原堆顶地址，失败时返回 (void *)-1。
 */
void *_sbrk(ptrdiff_t increment)
{
    static uintptr_t heap_end = (uintptr_t)&_heap_start;
    uintptr_t previous_end = heap_end;

    if (increment >= 0)
    {
        if ((uintptr_t)increment <= (uintptr_t)&_heap_end - heap_end)
        {
            heap_end += (uintptr_t)increment;
            return (void *)previous_end;
        }
    }
    else
    {
        uintptr_t decrement = 0u - (uintptr_t)increment;
        if (decrement <= heap_end - (uintptr_t)&_heap_start)
        {
            heap_end -= decrement;
            return (void *)previous_end;
        }
    }

    errno = ENOMEM;
    return (void *)-1;
}
