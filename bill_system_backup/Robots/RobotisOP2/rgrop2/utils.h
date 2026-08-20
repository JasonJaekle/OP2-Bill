#pragma once
#include <stddef.h>


#ifndef _UNALIGNED

#if defined _M_X64 || defined _M_ARM || defined _M_ARM64
    #define _UNALIGNED __unaligned
#else
    #define _UNALIGNED
#endif

#endif//_UNALIGNED

//Expands to the number of elements declared in a static array
#ifndef _countof

template <typename _CountofType, size_t _SizeOfArray>
    char (*__countof_helper(_UNALIGNED _CountofType (&_Array)[_SizeOfArray]))[_SizeOfArray];

#define __crt_countof(_Array) (sizeof(*__countof_helper(_Array)) + 0)
#define _countof __crt_countof

#endif//_countof