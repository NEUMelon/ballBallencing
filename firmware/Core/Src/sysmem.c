/* 标准库的堆内存分配接口。
 * Copyright (c) 2024 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#include <errno.h>
#include <stdint.h>

/* 记录当前堆尾，供下次申请内存时接着分配。 */
static uint8_t *__sbrk_heap_end = NULL;

/* 标准库申请堆空间时调用。incr 为申请的字节数，成功返回原堆尾作为这次分配的起点。
 * 上限由链接脚本中的栈顶和预留栈大小确定，越界时设置内存不足错误并返回 (void *)-1。 */
void *_sbrk(ptrdiff_t incr)
{
  extern uint8_t _end;
  extern uint8_t _estack;
  extern uint32_t _Min_Stack_Size;
  const uint32_t stack_limit = (uint32_t)&_estack - (uint32_t)&_Min_Stack_Size;
  const uint8_t *max_heap = (uint8_t *)stack_limit;
  uint8_t *prev_heap_end;

  /* 首次分配时从链接脚本指定的堆起点开始。 */
  if (NULL == __sbrk_heap_end)
  {
    __sbrk_heap_end = &_end;
  }

  /* 检查新堆尾是否进入主栈保留区。 */
  if (__sbrk_heap_end + incr > max_heap)
  {
    errno = ENOMEM;
    return (void *)-1;
  }

  prev_heap_end = __sbrk_heap_end;
  __sbrk_heap_end += incr;

  return (void *)prev_heap_end;
}
