#ifndef HPP_FCL_CONFIG_HH_COMPAT_SHIM
#define HPP_FCL_CONFIG_HH_COMPAT_SHIM

// Local shim to include coal while silencing migration message.
// Must appear before including coal headers so pragma message is disabled.
#ifndef HPP_FCL_SILENCE_MIGRATION_MESSAGE
#define HPP_FCL_SILENCE_MIGRATION_MESSAGE 1
#endif

// Some distros emit the pragma from coal.hpp unconditionally. As a guard,
// define a macro expected by projects to quiet custom messages when present.
#ifndef COAL_SILENCE_HPP_FCL_MESSAGE
#define COAL_SILENCE_HPP_FCL_MESSAGE 1
#endif

// Backward compatibility define expected by downstream code
#ifndef COAL_BACKWARD_COMPATIBILITY_WITH_HPP_FCL
#define COAL_BACKWARD_COMPATIBILITY_WITH_HPP_FCL
#endif

// Provide hpp-fcl version macros expected by Pinocchio
#ifndef HPP_FCL_VERSION_MAJOR
#define HPP_FCL_VERSION_MAJOR 3
#endif
#ifndef HPP_FCL_VERSION_MINOR
#define HPP_FCL_VERSION_MINOR 0
#endif
#ifndef HPP_FCL_VERSION_PATCH
#define HPP_FCL_VERSION_PATCH 0
#endif
#ifndef HPP_FCL_VERSION_AT_LEAST
// Integer comparison compatible macro
#define HPP_FCL_VERSION_AT_LEAST(MAJ, MIN, PAT) \
  ((HPP_FCL_VERSION_MAJOR > (MAJ)) || \
   (HPP_FCL_VERSION_MAJOR == (MAJ) && HPP_FCL_VERSION_MINOR > (MIN)) || \
   (HPP_FCL_VERSION_MAJOR == (MAJ) && HPP_FCL_VERSION_MINOR == (MIN) && HPP_FCL_VERSION_PATCH >= (PAT)))
#endif

// Pull actual coal config
#include <coal/config.hh>

#endif // HPP_FCL_CONFIG_HH_COMPAT_SHIM