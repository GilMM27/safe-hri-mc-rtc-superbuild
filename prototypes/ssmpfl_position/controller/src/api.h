#pragma once

#if defined _WIN32 || defined __CYGWIN__
#  define KinovaPositionSSMPFLDamperController_DLLIMPORT __declspec(dllimport)
#  define KinovaPositionSSMPFLDamperController_DLLEXPORT __declspec(dllexport)
#  define KinovaPositionSSMPFLDamperController_DLLLOCAL
#elif defined __GNUC__ && __GNUC__ >= 4
#  define KinovaPositionSSMPFLDamperController_DLLIMPORT __attribute__((visibility("default")))
#  define KinovaPositionSSMPFLDamperController_DLLEXPORT __attribute__((visibility("default")))
#  define KinovaPositionSSMPFLDamperController_DLLLOCAL __attribute__((visibility("hidden")))
#else
#  define KinovaPositionSSMPFLDamperController_DLLIMPORT
#  define KinovaPositionSSMPFLDamperController_DLLEXPORT
#  define KinovaPositionSSMPFLDamperController_DLLLOCAL
#endif

#ifdef KinovaPositionSSMPFLDamperController_STATIC
#  define KinovaPositionSSMPFLDamperController_DLLAPI
#else
#  ifdef KinovaPositionSSMPFLDamperController_EXPORTS
#    define KinovaPositionSSMPFLDamperController_DLLAPI KinovaPositionSSMPFLDamperController_DLLEXPORT
#  else
#    define KinovaPositionSSMPFLDamperController_DLLAPI KinovaPositionSSMPFLDamperController_DLLIMPORT
#  endif
#endif
