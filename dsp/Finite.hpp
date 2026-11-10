// SPDX-License-Identifier: PolyForm-Shield-1.0.0
#pragma once
// isFinite qui survit a -ffast-math. Sous -ffast-math (-ffinite-math-only), g++ et clang
// plient std::isfinite a true : les gardes du solveur deviennent muettes et un pas de
// Newton qui diverge n'est plus rejete. Le Bela compile ainsi. Le test des bits
// d'exposant est le meme resultat que std::isfinite, sans dependre des options.
#include <cstdint>
#include <cstring>

namespace siren {
inline bool isFinite(double x)
{
    std::uint64_t b; std::memcpy(&b, &x, sizeof b);
    return (b & 0x7ff0000000000000ull) != 0x7ff0000000000000ull;
}
inline bool isFinite(float x)
{
    std::uint32_t b; std::memcpy(&b, &x, sizeof b);
    return (b & 0x7f800000u) != 0x7f800000u;
}
} // namespace siren
