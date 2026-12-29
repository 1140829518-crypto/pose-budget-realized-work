#ifndef BSRW_OFFLINE_PILOT_ROOT_POLICY_H
#define BSRW_OFFLINE_PILOT_ROOT_POLICY_H

#include <cstring>

// This candidate is bound to one new, dedicated experiment workspace. The
// explicit environment value must match it exactly; no historical phase root
// or caller-selected arbitrary path is accepted.
namespace BSRWOfflinePilot {
static const char kApprovedOutputRoot[] =
    "/var/lib/bsrw/runs";
inline bool RootApproved(const char* value) {
    return value && std::strcmp(value, kApprovedOutputRoot) == 0;
}
}

#endif
