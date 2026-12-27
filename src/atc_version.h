/**
 * @file        atc_version.h
 * @brief       The version of atc, written by libNIMA from libnima.yml.
 *
 * Change version: in libnima.yml, not this file. libNIMA writes it again on every
 * install, and its editor whenever it saves libnima.yml.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ATC_VERSION_H
#define ATC_VERSION_H

#define ATC_VERSION_MAJOR      5
#define ATC_VERSION_MINOR      0
#define ATC_VERSION_PATCH      0

/** The version as one number, for #if ATC_VERSION >= ATC_VERSION_OF(1, 2, 0). */
#define ATC_VERSION_OF(major, minor, patch)  ((major) * 65536UL + (minor) * 256UL + (patch))
#define ATC_VERSION            ATC_VERSION_OF(ATC_VERSION_MAJOR, ATC_VERSION_MINOR, ATC_VERSION_PATCH)

/** The version as text, such as "1.2.0", made from the three numbers. */
#define ATC_VERSION_STRING     ATC_VERSION_TEXT(ATC_VERSION_MAJOR) "." \
                               ATC_VERSION_TEXT(ATC_VERSION_MINOR) "." \
                               ATC_VERSION_TEXT(ATC_VERSION_PATCH)
#define ATC_VERSION_TEXT(x)    ATC_VERSION_TEXT_(x)
#define ATC_VERSION_TEXT_(x)   #x

#endif /* ATC_VERSION_H */
