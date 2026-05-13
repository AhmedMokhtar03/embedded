/**
 * Std_Types.h
 */

#ifndef STD_TYPES_H
#define STD_TYPES_H

typedef unsigned char uint8;
typedef signed char int8;
typedef unsigned short uint16;
typedef signed short int16;
typedef unsigned long uint32;
typedef signed long int32;
typedef unsigned long long uint64;
typedef signed long long int64;

typedef float float32;
typedef double float64;

typedef uint8 boolean;

#ifndef TRUE
#define TRUE  1U
#endif

#ifndef FALSE
#define FALSE 0U
#endif

#ifndef NULL
#define NULL ((void*)0)
#endif

#endif /* STD_TYPES_H */
