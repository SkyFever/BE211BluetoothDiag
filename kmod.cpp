// SPDX-License-Identifier: GPL-2.0-or-later
#include <mach/mach_types.h>
#include <mach/kmod.h>
extern "C" kern_return_t _start(kmod_info_t *, void *);
extern "C" kern_return_t _stop(kmod_info_t *, void *);
extern "C" kern_return_t BE211BTDiag_start(kmod_info_t *, void *) { return KERN_SUCCESS; }
extern "C" kern_return_t BE211BTDiag_stop(kmod_info_t *, void *) { return KERN_SUCCESS; }
KMOD_EXPLICIT_DECL(com.k.BE211BluetoothDiag, "0.1.0", _start, _stop)
__attribute__((visibility("hidden"))) kmod_start_func_t *_realmain = BE211BTDiag_start;
__attribute__((visibility("hidden"))) kmod_stop_func_t *_antimain = BE211BTDiag_stop;
__attribute__((visibility("hidden"))) int _kext_apple_cc = 6000;
