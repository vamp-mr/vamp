#include <cstdio>
#include <vector>

#include <vamp/collision/capt.hh>

namespace
{
    using vamp::collision::CAPT;
    using vamp::collision::Point;

    auto check(const CAPT &tree, const Point &center, float radius, bool expected) -> bool
    {
        using V = CAPT::FVectorT;
        const bool scalar = tree.collides(center, radius);
        const bool simd =
            tree.collides_simd({V::fill(center[0]), V::fill(center[1]), V::fill(center[2])}, V::fill(radius));
        if (scalar != expected or simd != expected)
        {
            std::fprintf(
                stderr,
                "center=(%g, %g, %g) radius=%g: expected %d, scalar %d, SIMD %d\n",
                center[0],
                center[1],
                center[2],
                radius,
                expected,
                scalar,
                simd);
            return false;
        }

        return true;
    }
}  // namespace

int main()
{
    // The root splits at x = 0. Only the last point in the left half is near the split.
    const std::vector<Point> points{
        {-1.F, 0.F, 0.F}, {-0.01F, 0.F, 0.F}, {0.01F, 0.5F, 0.F}, {1.F, 1.F, 0.F}};
    const CAPT tree(points, 0.001F, 0.1F, 0.F);
    bool ok = check(tree, {0.001F, 0.F, 0.F}, 0.02F, true);
    ok &= check(tree, {-0.001F, 0.5F, 0.F}, 0.02F, true);
    ok &= check(tree, {0.001F, 0.25F, 0.F}, 0.02F, false);

    // The nearest point across the split is 0.011 away, beyond r_max but within r + r_point.
    const CAPT padded(points, 0.001F, 0.008F, 0.008F);
    ok &= check(padded, {-0.001F, 0.5F, 0.F}, 0.005F, true);
    ok &= check(padded, {0.001F, 0.F, 0.F}, 0.005F, true);
    return ok ? 0 : 1;
}
