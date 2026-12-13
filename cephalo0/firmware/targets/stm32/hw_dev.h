/* Device selection for the register headers.  The build defines exactly one CX_DEV_xxx (cmake/target.cmake, tests/regmodel); CX_FAM_G4 and CX_FAM_G0 follow from it. */
#pragma once
#if defined(CX_DEV_G474) || defined(CX_DEV_G431)
#define CX_FAM_G4 1
#elif defined(CX_DEV_G071) || defined(CX_DEV_G031)
#define CX_FAM_G0 1
#else
#error "define one of CX_DEV_G474, CX_DEV_G431, CX_DEV_G071, CX_DEV_G031"
#endif
