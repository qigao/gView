#include "msdf_generator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace gcanvas::detail
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1e-12;
// Chlumsky's default angle threshold (~3.0 rad -> sin(3.0) ~= 0.1411, ~8 deg corner sensitivity).
constexpr double kAngleThreshold = 3.0;

struct Vec2d
{
    double x = 0.0;
    double y = 0.0;

    Vec2d operator+(const Vec2d& o) const { return {x + o.x, y + o.y}; }
    Vec2d operator-(const Vec2d& o) const { return {x - o.x, y - o.y}; }
    Vec2d operator*(double s) const { return {x * s, y * s}; }
    Vec2d operator/(double s) const { return {x / s, y / s}; }
};

double dot(const Vec2d& a, const Vec2d& b) { return a.x * b.x + a.y * b.y; }
double cross(const Vec2d& a, const Vec2d& b) { return a.x * b.y - a.y * b.x; }
double length_sq(const Vec2d& v) { return v.x * v.x + v.y * v.y; }
double length(const Vec2d& v) { return std::sqrt(length_sq(v)); }

Vec2d normalize_or_zero(const Vec2d& v)
{
    const double len = length(v);
    if (len > kEpsilon)
        return {v.x / len, v.y / len};
    return {0.0, 0.0};
}

double non_zero_sign(double n) { return n >= 0.0 ? 1.0 : -1.0; }

double median3(double a, double b, double c)
{
    return std::max(std::min(a, b), std::min(std::max(a, b), c));
}

struct SignedDistance
{
    double distance = -std::numeric_limits<double>::max();
    double dot_ortho = 0.0;

    bool is_closer_than(const SignedDistance& other) const
    {
        const double a = std::fabs(distance);
        const double b = std::fabs(other.distance);
        if (std::fabs(a - b) > 1e-9)
            return a < b;
        return dot_ortho < other.dot_ortho;
    }
};

enum EdgeColor : std::uint8_t
{
    COLOR_BLACK = 0,
    COLOR_RED = 1,
    COLOR_GREEN = 2,
    COLOR_YELLOW = 3,  // R | G
    COLOR_BLUE = 4,
    COLOR_MAGENTA = 5, // R | B
    COLOR_CYAN = 6,    // G | B
    COLOR_WHITE = 7,   // R | G | B
};

enum class EdgeKind : std::uint8_t
{
    Linear,
    Quadratic,
    Cubic,
};

// Solves a*x^2 + b*x + c = 0. Returns number of real roots in x[0..1].
int solve_quadratic(double x[2], double a, double b, double c)
{
    if (a == 0.0 || std::fabs(b) > 1e12 * std::fabs(a))
    {
        if (b == 0.0)
            return 0;
        x[0] = -c / b;
        return 1;
    }
    double dscr = b * b - 4.0 * a * c;
    if (dscr > 0.0)
    {
        dscr = std::sqrt(dscr);
        x[0] = (-b + dscr) / (2.0 * a);
        x[1] = (-b - dscr) / (2.0 * a);
        return 2;
    }
    if (dscr == 0.0)
    {
        x[0] = -b / (2.0 * a);
        return 1;
    }
    return 0;
}

// Solves x^3 + a*x^2 + b*x + c = 0 (Chlumsky/msdfgen solveCubicNormed).
int solve_cubic_normed(double x[3], double a, double b, double c)
{
    const double a2 = a * a;
    double q = (a2 - 3.0 * b) / 9.0;
    const double r = (a * (2.0 * a2 - 9.0 * b) + 27.0 * c) / 54.0;
    const double r2 = r * r;
    const double q3 = q * q * q;
    a /= 3.0;
    if (r2 < q3)
    {
        double t = r / std::sqrt(q3);
        t = std::clamp(t, -1.0, 1.0);
        t = std::acos(t);
        q = -2.0 * std::sqrt(q);
        x[0] = q * std::cos(t / 3.0) - a;
        x[1] = q * std::cos((t + 2.0 * kPi) / 3.0) - a;
        x[2] = q * std::cos((t - 2.0 * kPi) / 3.0) - a;
        return 3;
    }
    double u = (r < 0.0 ? 1.0 : -1.0) * std::cbrt(std::fabs(r) + std::sqrt(r2 - q3));
    double v = (u == 0.0) ? 0.0 : q / u;
    x[0] = (u + v) - a;
    if (u == v || std::fabs(u - v) < 1e-12 * std::fabs(u + v))
    {
        x[1] = -0.5 * (u + v) - a;
        return 2;
    }
    return 1;
}

int solve_cubic(double x[3], double a, double b, double c, double d)
{
    if (a != 0.0)
    {
        const double bn = b / a;
        if (std::fabs(bn) < 1e6)
            return solve_cubic_normed(x, bn, c / a, d / a);
    }
    return solve_quadratic(x, b, c, d);
}

struct EdgeSegment
{
    EdgeKind kind = EdgeKind::Linear;
    Vec2d p[4]{};
    EdgeColor color = COLOR_WHITE;

    Vec2d point(double t) const
    {
        const double u = 1.0 - t;
        switch (kind)
        {
        case EdgeKind::Linear:
            return p[0] * u + p[1] * t;
        case EdgeKind::Quadratic:
            return p[0] * (u * u) + p[1] * (2.0 * u * t) + p[2] * (t * t);
        case EdgeKind::Cubic:
            return p[0] * (u * u * u) + p[1] * (3.0 * u * u * t) +
                   p[2] * (3.0 * u * t * t) + p[3] * (t * t * t);
        }
        return p[0];
    }

    Vec2d direction(double t) const
    {
        const double u = 1.0 - t;
        switch (kind)
        {
        case EdgeKind::Linear:
            return p[1] - p[0];
        case EdgeKind::Quadratic: {
            Vec2d d = (p[1] - p[0]) * (2.0 * u) + (p[2] - p[1]) * (2.0 * t);
            if (length_sq(d) <= kEpsilon)
                d = p[2] - p[0];
            return d;
        }
        case EdgeKind::Cubic: {
            Vec2d d = (p[1] - p[0]) * (3.0 * u * u) +
                      (p[2] - p[1]) * (6.0 * u * t) +
                      (p[3] - p[2]) * (3.0 * t * t);
            if (length_sq(d) <= kEpsilon)
            {
                if (t == 0.0) d = p[2] - p[0];
                else if (t == 1.0) d = p[3] - p[1];
                if (length_sq(d) <= kEpsilon) d = p[3] - p[0];
            }
            return d;
        }
        }
        return {};
    }

    void reverse()
    {
        switch (kind)
        {
        case EdgeKind::Linear:
            std::swap(p[0], p[1]);
            break;
        case EdgeKind::Quadratic:
            std::swap(p[0], p[2]);
            break;
        case EdgeKind::Cubic:
            std::swap(p[0], p[3]);
            std::swap(p[1], p[2]);
            break;
        }
    }

    std::array<EdgeSegment, 3> split_in_thirds() const
    {
        std::array<EdgeSegment, 3> out{};
        if (kind == EdgeKind::Linear)
        {
            const Vec2d a = point(1.0 / 3.0);
            const Vec2d b = point(2.0 / 3.0);
            out[0] = {EdgeKind::Linear, {p[0], a, {}, {}}, color};
            out[1] = {EdgeKind::Linear, {a, b, {}, {}}, color};
            out[2] = {EdgeKind::Linear, {b, p[1], {}, {}}, color};
        }
        else if (kind == EdgeKind::Quadratic)
        {
            const Vec2d m1 = point(1.0 / 3.0);
            const Vec2d m2 = point(2.0 / 3.0);
            const Vec2d c0 = p[0] * (2.0 / 3.0) + p[1] * (1.0 / 3.0);
            const Vec2d c1 = (p[0] + p[1] * 4.0 + p[2]) * (1.0 / 6.0);
            // Mid-third quadratic control point: exact subdivision on [1/3, 2/3]
            const Vec2d c_mid = (p[0] * (1.0 / 3.0) + p[1] * (2.0 / 3.0)) * (1.0 / 3.0) +
                                (p[1] * (1.0 / 3.0) + p[2] * (2.0 / 3.0)) * (2.0 / 3.0);
            (void)c1;
            const Vec2d c2 = p[1] * (1.0 / 3.0) + p[2] * (2.0 / 3.0);
            out[0] = {EdgeKind::Quadratic, {p[0], c0, m1, {}}, color};
            out[1] = {EdgeKind::Quadratic, {m1, c_mid, m2, {}}, color};
            out[2] = {EdgeKind::Quadratic, {m2, c2, p[2], {}}, color};
        }
        else
        {
            const Vec2d m1 = point(1.0 / 3.0);
            const Vec2d m2 = point(2.0 / 3.0);
            const Vec2d d0 = p[0] * (2.0 / 3.0) + p[1] * (1.0 / 3.0);
            const Vec2d d1 = (p[0] * 4.0 + p[1] * 4.0 + p[2]) * (1.0 / 9.0);
            const Vec2d e0 = (p[0] * 2.0 + p[1] * 4.0 + p[2] * 3.0) * (1.0 / 9.0);
            const Vec2d e1 = (p[1] * 3.0 + p[2] * 4.0 + p[3] * 2.0) * (1.0 / 9.0);
            const Vec2d f0 = (p[1] + p[2] * 4.0 + p[3] * 4.0) * (1.0 / 9.0);
            const Vec2d f1 = p[2] * (1.0 / 3.0) + p[3] * (2.0 / 3.0);
            out[0] = {EdgeKind::Cubic, {p[0], d0, d1, m1}, color};
            out[1] = {EdgeKind::Cubic, {m1, e0, e1, m2}, color};
            out[2] = {EdgeKind::Cubic, {m2, f0, f1, p[3]}, color};
        }
        return out;
    }

    SignedDistance signed_distance(const Vec2d& origin, double& param) const
    {
        if (kind == EdgeKind::Linear)
        {
            const Vec2d aq = origin - p[0];
            const Vec2d ab = p[1] - p[0];
            const double ab_len_sq = dot(ab, ab);
            param = ab_len_sq > kEpsilon ? dot(aq, ab) / ab_len_sq : 0.0;
            const Vec2d eq = (param > 0.5 ? p[1] : p[0]) - origin;
            const double endpoint_dist = length(eq);
            if (param > 0.0 && param < 1.0)
            {
                const Vec2d ortho_dir = normalize_or_zero({ab.y, -ab.x});
                const double ortho_dist = dot(ortho_dir, aq);
                if (std::fabs(ortho_dist) < endpoint_dist)
                    return {ortho_dist, 0.0};
            }
            const double sign = non_zero_sign(cross(aq, ab));
            const double ortho = std::fabs(dot(normalize_or_zero(ab), normalize_or_zero(eq)));
            return {sign * endpoint_dist, ortho};
        }

        if (kind == EdgeKind::Quadratic)
        {
            const Vec2d qa = p[0] - origin;
            const Vec2d ab = p[1] - p[0];
            const Vec2d br = (p[2] - p[1]) - ab;
            const double a = dot(br, br);
            const double b = 3.0 * dot(ab, br);
            const double c = 2.0 * dot(ab, ab) + dot(qa, br);
            const double d = dot(qa, ab);
            double t[3]{};
            const int solutions = solve_cubic(t, a, b, c, d);

            Vec2d ep_dir = direction(0.0);
            double min_dist = non_zero_sign(cross(ep_dir, qa)) * length(qa);
            param = -dot(qa, ep_dir) / std::max(dot(ep_dir, ep_dir), kEpsilon);
            {
                ep_dir = direction(1.0);
                const Vec2d qb = p[2] - origin;
                const double dist = length(qb);
                if (dist < std::fabs(min_dist))
                {
                    min_dist = non_zero_sign(cross(ep_dir, qb)) * dist;
                    param = dot(origin - p[1], ep_dir) / std::max(dot(ep_dir, ep_dir), kEpsilon);
                }
            }
            for (int i = 0; i < solutions; ++i)
            {
                if (t[i] > 0.0 && t[i] < 1.0)
                {
                    const Vec2d qe = qa + ab * (2.0 * t[i]) + br * (t[i] * t[i]);
                    const double dist = length(qe);
                    if (dist <= std::fabs(min_dist))
                    {
                        min_dist = non_zero_sign(cross(ab + br * t[i], qe)) * dist;
                        param = t[i];
                    }
                }
            }
            if (param >= 0.0 && param <= 1.0)
                return {min_dist, 0.0};
            if (param < 0.5)
                return {min_dist, std::fabs(dot(normalize_or_zero(direction(0.0)), normalize_or_zero(qa)))};
            return {min_dist, std::fabs(dot(normalize_or_zero(direction(1.0)), normalize_or_zero(p[2] - origin)))};
        }

        // Cubic Bezier (Chlumsky/msdfgen 4-interval search + Newton refinement)
        const Vec2d qa = p[0] - origin;
        const Vec2d ab = p[1] - p[0];
        const Vec2d br = (p[2] - p[1]) - ab;
        const Vec2d as = (p[3] - p[2]) - (p[2] - p[1]) - br;

        Vec2d ep_dir = direction(0.0);
        double min_dist = non_zero_sign(cross(ep_dir, qa)) * length(qa);
        param = -dot(qa, ep_dir) / std::max(dot(ep_dir, ep_dir), kEpsilon);
        {
            ep_dir = direction(1.0);
            const Vec2d qb = p[3] - origin;
            const double dist = length(qb);
            if (dist < std::fabs(min_dist))
            {
                min_dist = non_zero_sign(cross(ep_dir, qb)) * dist;
                param = dot(ep_dir - qb, ep_dir) / std::max(dot(ep_dir, ep_dir), kEpsilon);
            }
        }
        constexpr int kSearchStarts = 4;
        for (int i = 0; i <= kSearchStarts; ++i)
        {
            double t = static_cast<double>(i) / static_cast<double>(kSearchStarts);
            Vec2d qe = qa + ab * (3.0 * t) + br * (3.0 * t * t) + as * (t * t * t);
            for (int step = 0; step < 4; ++step)
            {
                const Vec2d d1 = ab * 3.0 + br * (6.0 * t) + as * (3.0 * t * t);
                const Vec2d d2 = br * 6.0 + as * (6.0 * t);
                const double denom = dot(d1, d1) + dot(qe, d2);
                if (std::fabs(denom) <= kEpsilon)
                    break;
                t -= dot(qe, d1) / denom;
                if (t <= 0.0 || t >= 1.0)
                    break;
                qe = qa + ab * (3.0 * t) + br * (3.0 * t * t) + as * (t * t * t);
                const double dist = length(qe);
                if (dist < std::fabs(min_dist))
                {
                    min_dist = non_zero_sign(cross(d1, qe)) * dist;
                    param = t;
                }
            }
        }
        if (param >= 0.0 && param <= 1.0)
            return {min_dist, 0.0};
        if (param < 0.5)
            return {min_dist, std::fabs(dot(normalize_or_zero(direction(0.0)), normalize_or_zero(qa)))};
        return {min_dist, std::fabs(dot(normalize_or_zero(direction(1.0)), normalize_or_zero(p[3] - origin)))};
    }

    void distance_to_perpendicular(SignedDistance& sd, const Vec2d& origin, double param) const
    {
        if (param < 0.0)
        {
            const Vec2d dir = normalize_or_zero(direction(0.0));
            const Vec2d aq = origin - p[0];
            const double ts = dot(aq, dir);
            if (ts < 0.0)
            {
                const double pseudo = cross(aq, dir);
                if (std::fabs(pseudo) <= std::fabs(sd.distance))
                {
                    sd.distance = pseudo;
                    sd.dot_ortho = 0.0;
                }
            }
        }
        else if (param > 1.0)
        {
            const Vec2d dir = normalize_or_zero(direction(1.0));
            const Vec2d end_pt = (kind == EdgeKind::Linear)      ? p[1]
                                 : (kind == EdgeKind::Quadratic) ? p[2]
                                                                 : p[3];
            const Vec2d bq = origin - end_pt;
            const double ts = dot(bq, dir);
            if (ts > 0.0)
            {
                const double pseudo = cross(bq, dir);
                if (std::fabs(pseudo) <= std::fabs(sd.distance))
                {
                    sd.distance = pseudo;
                    sd.dot_ortho = 0.0;
                }
            }
        }
    }

    // Horizontal ray-crossing winding delta for ray (origin.x .. +inf, origin.y).
    // Collects all (x_cross, delta_w) intersections at a fixed scanline y.
    struct RowCrossing
    {
        double x = 0.0;
        int delta = 0;
    };

    void collect_row_crossings(double py, std::vector<RowCrossing>& out) const
    {
        if (kind == EdgeKind::Linear)
        {
            const double y0 = p[0].y - py;
            const double y1 = p[1].y - py;
            if ((y0 <= 0.0 && y1 > 0.0) || (y1 <= 0.0 && y0 > 0.0))
            {
                const double t = -y0 / (y1 - y0);
                const double x = p[0].x + (p[1].x - p[0].x) * t;
                out.push_back({x, (y1 > y0) ? 1 : -1});
            }
            return;
        }
        if (kind == EdgeKind::Quadratic)
        {
            const double a = p[0].y - 2.0 * p[1].y + p[2].y;
            const double b = 2.0 * (p[1].y - p[0].y);
            const double c = p[0].y - py;
            double roots[2]{};
            const int n = solve_quadratic(roots, a, b, c);
            for (int i = 0; i < n; ++i)
            {
                const double t = roots[i];
                if (t < 0.0 || t > 1.0)
                    continue;
                const Vec2d dir = direction(t);
                if (std::fabs(dir.y) <= kEpsilon)
                    continue;
                if ((t == 0.0 && dir.y < 0.0) || (t == 1.0 && dir.y > 0.0))
                    continue;
                out.push_back({point(t).x, (dir.y > 0.0) ? 1 : -1});
            }
            return;
        }
        // Cubic
        const double a = -p[0].y + 3.0 * p[1].y - 3.0 * p[2].y + p[3].y;
        const double b = 3.0 * (p[0].y - 2.0 * p[1].y + p[2].y);
        const double c = 3.0 * (p[1].y - p[0].y);
        const double d = p[0].y - py;
        double roots[3]{};
        const int n = solve_cubic(roots, a, b, c, d);
        for (int i = 0; i < n; ++i)
        {
            const double t = roots[i];
            if (t < 0.0 || t > 1.0)
                continue;
            const Vec2d dir = direction(t);
            if (std::fabs(dir.y) <= kEpsilon)
                continue;
            if ((t == 0.0 && dir.y < 0.0) || (t == 1.0 && dir.y > 0.0))
                continue;
            out.push_back({point(t).x, (dir.y > 0.0) ? 1 : -1});
        }
    }
};

struct Contour
{
    std::vector<EdgeSegment> edges;

    double signed_area() const
    {
        double area = 0.0;
        for (const auto& e : edges)
        {
            const Vec2d a = e.point(0.0);
            const Vec2d b = e.point(0.5);
            const Vec2d c = e.point(1.0);
            area += cross(a, b) + cross(b, c);
        }
        return area * 0.5;
    }
};

struct Shape
{
    std::vector<Contour> contours;
    bool even_odd = false;
};

struct DecomposeState
{
    Shape* shape = nullptr;
    Contour* current = nullptr;
    Vec2d pen{};
};

Vec2d ft_point(const FT_Vector* v)
{
    return {static_cast<double>(v->x) / 64.0, static_cast<double>(v->y) / 64.0};
}

int ft_move_to(const FT_Vector* to, void* user)
{
    auto* st = static_cast<DecomposeState*>(user);
    if (!st->current || !st->current->edges.empty())
    {
        st->shape->contours.emplace_back();
        st->current = &st->shape->contours.back();
    }
    st->pen = ft_point(to);
    return 0;
}

int ft_line_to(const FT_Vector* to, void* user)
{
    auto* st = static_cast<DecomposeState*>(user);
    const Vec2d end = ft_point(to);
    if (length_sq(end - st->pen) > 1e-8)
    {
        st->current->edges.push_back({EdgeKind::Linear, {st->pen, end, {}, {}}, COLOR_WHITE});
    }
    st->pen = end;
    return 0;
}

int ft_conic_to(const FT_Vector* ctrl, const FT_Vector* to, void* user)
{
    auto* st = static_cast<DecomposeState*>(user);
    const Vec2d c = ft_point(ctrl);
    const Vec2d end = ft_point(to);
    if (length_sq(end - st->pen) > 1e-8 || length_sq(c - st->pen) > 1e-8)
    {
        st->current->edges.push_back({EdgeKind::Quadratic, {st->pen, c, end, {}}, COLOR_WHITE});
    }
    st->pen = end;
    return 0;
}

int ft_cubic_to(const FT_Vector* c1, const FT_Vector* c2, const FT_Vector* to, void* user)
{
    auto* st = static_cast<DecomposeState*>(user);
    const Vec2d p1 = ft_point(c1);
    const Vec2d p2 = ft_point(c2);
    const Vec2d end = ft_point(to);
    if (length_sq(end - st->pen) > 1e-8 || length_sq(p1 - st->pen) > 1e-8 ||
        length_sq(p2 - st->pen) > 1e-8)
    {
        st->current->edges.push_back({EdgeKind::Cubic, {st->pen, p1, p2, end}, COLOR_WHITE});
    }
    st->pen = end;
    return 0;
}

bool is_corner(const Vec2d& a_dir, const Vec2d& b_dir, double cross_threshold)
{
    return dot(a_dir, b_dir) <= 0.0 || std::fabs(cross(a_dir, b_dir)) > cross_threshold;
}

void switch_color(EdgeColor& color, std::uint64_t& seed, EdgeColor banned = COLOR_BLACK)
{
    const EdgeColor combined = static_cast<EdgeColor>(color & banned);
    if (combined == COLOR_RED || combined == COLOR_GREEN || combined == COLOR_BLUE)
    {
        color = static_cast<EdgeColor>(combined ^ COLOR_WHITE);
        return;
    }
    if (color == COLOR_BLACK || color == COLOR_WHITE)
    {
        constexpr EdgeColor kStart[3] = {COLOR_CYAN, COLOR_MAGENTA, COLOR_YELLOW};
        color = kStart[seed % 3];
        seed /= 3;
        return;
    }
    const int shifted = color << (1 + static_cast<int>(seed & 1U));
    color = static_cast<EdgeColor>((shifted | (shifted >> 3)) & COLOR_WHITE);
    seed >>= 1;
}

void edge_coloring_simple(Shape& shape, double angle_threshold, std::uint64_t seed = 0)
{
    const double cross_threshold = std::sin(angle_threshold);
    std::vector<std::size_t> corners;

    for (auto& contour : shape.contours)
    {
        if (contour.edges.empty())
            continue;
        corners.clear();

        Vec2d prev_dir = normalize_or_zero(contour.edges.back().direction(1.0));
        for (std::size_t i = 0; i < contour.edges.size(); ++i)
        {
            const Vec2d cur_dir = normalize_or_zero(contour.edges[i].direction(0.0));
            if (is_corner(prev_dir, cur_dir, cross_threshold))
                corners.push_back(i);
            prev_dir = normalize_or_zero(contour.edges[i].direction(1.0));
        }

        if (corners.empty())
        {
            for (auto& e : contour.edges)
                e.color = COLOR_WHITE;
        }
        else if (corners.size() == 1)
        {
            EdgeColor colors[3] = {COLOR_WHITE, COLOR_WHITE, COLOR_WHITE};
            switch_color(colors[0], seed);
            colors[2] = colors[0];
            switch_color(colors[2], seed);
            const std::size_t corner = corners[0];
            if (contour.edges.size() >= 3)
            {
                const std::size_t m = contour.edges.size();
                for (std::size_t i = 0; i < m; ++i)
                {
                    const std::size_t idx = (corner + i) % m;
                    const int slot = static_cast<int>((3.0 + 2.875 * static_cast<double>(i) /
                                                                static_cast<double>(m - 1)) -
                                                      1.4375 + 0.5) -
                                     2;
                    contour.edges[idx].color = colors[std::clamp(slot + 1, 0, 2)];
                }
            }
            else if (contour.edges.size() == 1)
            {
                auto parts = contour.edges[0].split_in_thirds();
                parts[0].color = colors[0];
                parts[1].color = colors[1];
                parts[2].color = colors[2];
                contour.edges.assign(parts.begin(), parts.end());
            }
            else
            {
                auto p0 = contour.edges[corner].split_in_thirds();
                auto p1 = contour.edges[(corner + 1) % 2].split_in_thirds();
                std::vector<EdgeSegment> next;
                next.reserve(6);
                p0[0].color = colors[0];
                p0[1].color = colors[0];
                p0[2].color = colors[1];
                p1[0].color = colors[1];
                p1[1].color = colors[2];
                p1[2].color = colors[2];
                next.insert(next.end(), p0.begin(), p0.end());
                next.insert(next.end(), p1.begin(), p1.end());
                contour.edges = std::move(next);
            }
        }
        else
        {
            const std::size_t corner_count = corners.size();
            const std::size_t m = contour.edges.size();
            std::size_t spline = 0;
            const std::size_t start = corners[0];
            EdgeColor color = COLOR_WHITE;
            switch_color(color, seed);
            const EdgeColor initial_color = color;
            for (std::size_t i = 0; i < m; ++i)
            {
                const std::size_t index = (start + i) % m;
                if (spline + 1 < corner_count && corners[spline + 1] == index)
                {
                    ++spline;
                    switch_color(color, seed,
                                 (spline == corner_count - 1) ? initial_color : COLOR_BLACK);
                }
                contour.edges[index].color = color;
            }
        }
    }
}

unsigned char pack_distance(double sd, double px_range)
{
    const double norm = 0.5 + sd / px_range;
    const double clamped = std::clamp(norm, 0.0, 1.0);
    return static_cast<unsigned char>(std::lround(clamped * 255.0));
}

} // namespace

bool generate_mtsdf_from_outline(const FT_Outline* outline,
                                 float px_range,
                                 unsigned int padding,
                                 MsdfGlyphBitmap& out)
{
    out = {};
    if (!outline || outline->n_contours <= 0 || outline->n_points <= 0)
        return false;

    Shape shape;
    shape.even_odd = (outline->flags & FT_OUTLINE_EVEN_ODD_FILL) != 0;

    FT_Outline_Funcs funcs{};
    funcs.move_to = &ft_move_to;
    funcs.line_to = &ft_line_to;
    funcs.conic_to = &ft_conic_to;
    funcs.cubic_to = &ft_cubic_to;

    DecomposeState state{&shape, nullptr, {}};
    if (FT_Outline_Decompose(const_cast<FT_Outline*>(outline), &funcs, &state) != 0)
        return false;

    // Remove empty contours
    shape.contours.erase(
        std::remove_if(shape.contours.begin(), shape.contours.end(),
                       [](const Contour& c) { return c.edges.empty(); }),
        shape.contours.end());
    if (shape.contours.empty())
        return false;

    // Normalize contour winding so filled regions have positive signed distance
    // under cross(origin - p0, direction): TrueType CW exteriors already satisfy
    // this; PostScript/CFF (FT_OUTLINE_REVERSE_FILL) CCW exteriors are reversed.
    if ((outline->flags & FT_OUTLINE_REVERSE_FILL) != 0)
    {
        for (auto& c : shape.contours)
        {
            std::reverse(c.edges.begin(), c.edges.end());
            for (auto& e : c.edges)
                e.reverse();
        }
    }

    // Compute exact bounding box from FreeType control box
    FT_BBox bbox{};
    FT_Outline_Get_CBox(outline, &bbox);
    const double min_x = std::floor(static_cast<double>(bbox.xMin) / 64.0) - static_cast<double>(padding);
    const double min_y = std::floor(static_cast<double>(bbox.yMin) / 64.0) - static_cast<double>(padding);
    const double max_x = std::ceil(static_cast<double>(bbox.xMax) / 64.0) + static_cast<double>(padding);
    const double max_y = std::ceil(static_cast<double>(bbox.yMax) / 64.0) + static_cast<double>(padding);

    const int width_i = static_cast<int>(max_x - min_x);
    const int height_i = static_cast<int>(max_y - min_y);
    if (width_i <= 0 || height_i <= 0 || width_i > 1024 || height_i > 1024)
        return false;

    edge_coloring_simple(shape, kAngleThreshold, 0);

    const unsigned int width = static_cast<unsigned int>(width_i);
    const unsigned int height = static_cast<unsigned int>(height_i);
    const double range = std::max(1.0, static_cast<double>(px_range));

    struct PreparedEdge
    {
        const EdgeSegment* edge = nullptr;
        double min_x = 0.0;
        double max_x = 0.0;
        double min_y = 0.0;
        double max_y = 0.0;
        EdgeColor color = COLOR_WHITE;
    };

    std::vector<PreparedEdge> prepared_edges;
    for (const auto& contour : shape.contours)
    {
        for (const auto& edge : contour.edges)
        {
            const int npts = (edge.kind == EdgeKind::Linear)      ? 2
                             : (edge.kind == EdgeKind::Quadratic) ? 3
                                                                  : 4;
            PreparedEdge pe{};
            pe.edge = &edge;
            pe.color = edge.color;
            pe.min_x = pe.max_x = edge.p[0].x;
            pe.min_y = pe.max_y = edge.p[0].y;
            for (int k = 1; k < npts; ++k)
            {
                if (edge.p[k].x < pe.min_x) pe.min_x = edge.p[k].x;
                if (edge.p[k].x > pe.max_x) pe.max_x = edge.p[k].x;
                if (edge.p[k].y < pe.min_y) pe.min_y = edge.p[k].y;
                if (edge.p[k].y > pe.max_y) pe.max_y = edge.p[k].y;
            }
            prepared_edges.push_back(pe);
        }
    }

    struct PixelSd
    {
        double r = 0.0;
        double g = 0.0;
        double b = 0.0;
        double a = 0.0; // true SDF
    };
    std::vector<PixelSd> grid(static_cast<std::size_t>(width) * height);
    std::vector<EdgeSegment::RowCrossing> row_crossings;
    row_crossings.reserve(16);

    for (unsigned int row = 0; row < height; ++row)
    {
        const double py = max_y - (static_cast<double>(row) + 0.5);
        row_crossings.clear();
        for (const auto& pe : prepared_edges)
        {
            if (py >= pe.min_y - kEpsilon && py <= pe.max_y + kEpsilon)
                pe.edge->collect_row_crossings(py, row_crossings);
        }

        for (unsigned int col = 0; col < width; ++col)
        {
            const double px = min_x + (static_cast<double>(col) + 0.5);
            const Vec2d p{px, py};

            int winding = 0;
            for (const auto& crossing : row_crossings)
            {
                if (crossing.x > px)
                    winding += crossing.delta;
            }

            struct ChannelBest
            {
                SignedDistance sd{};
                const EdgeSegment* edge = nullptr;
                double param = 0.0;
            };
            ChannelBest r_best{}, g_best{}, b_best{}, true_best{};

            for (const auto& pe : prepared_edges)
            {
                // Exact convex-hull AABB distance pruning: every point on a Bezier
                // segment lies inside its control-point bounding box, so if the
                // box is strictly farther than the worst relevant channel's best
                // distance, this edge cannot improve any channel.
                double worst = std::fabs(true_best.sd.distance);
                if (pe.color & COLOR_RED)
                    worst = (std::max)(worst, std::fabs(r_best.sd.distance));
                if (pe.color & COLOR_GREEN)
                    worst = (std::max)(worst, std::fabs(g_best.sd.distance));
                if (pe.color & COLOR_BLUE)
                    worst = (std::max)(worst, std::fabs(b_best.sd.distance));

                if (worst < 1.0e100)
                {
                    const double dx = (px < pe.min_x) ? (pe.min_x - px)
                                      : (px > pe.max_x ? (px - pe.max_x) : 0.0);
                    const double dy = (py < pe.min_y) ? (pe.min_y - py)
                                      : (py > pe.max_y ? (py - pe.max_y) : 0.0);
                    const double limit = worst + 1.0e-7;
                    if (dx * dx + dy * dy > limit * limit)
                        continue;
                }

                double param = 0.0;
                const SignedDistance sd = pe.edge->signed_distance(p, param);
                if (sd.is_closer_than(true_best.sd))
                {
                    true_best = {sd, pe.edge, param};
                }
                if ((pe.color & COLOR_RED) && sd.is_closer_than(r_best.sd))
                {
                    r_best = {sd, pe.edge, param};
                }
                if ((pe.color & COLOR_GREEN) && sd.is_closer_than(g_best.sd))
                {
                    g_best = {sd, pe.edge, param};
                }
                if ((pe.color & COLOR_BLUE) && sd.is_closer_than(b_best.sd))
                {
                    b_best = {sd, pe.edge, param};
                }
            }

            if (r_best.edge) r_best.edge->distance_to_perpendicular(r_best.sd, p, r_best.param);
            if (g_best.edge) g_best.edge->distance_to_perpendicular(g_best.sd, p, g_best.param);
            if (b_best.edge) b_best.edge->distance_to_perpendicular(b_best.sd, p, b_best.param);

            const bool inside = shape.even_odd ? ((winding & 1) != 0) : (winding != 0);
            const double true_mag = std::fabs(true_best.sd.distance);
            const double true_sd = inside ? true_mag : -true_mag;

            // Match sign of multi-channel fields when overlapping contours disagree
            // with the authoritative fill-rule winding sign.
            double rv = r_best.edge ? r_best.sd.distance : true_sd;
            double gv = g_best.edge ? g_best.sd.distance : true_sd;
            double bv = b_best.edge ? b_best.sd.distance : true_sd;

            const double med = median3(rv, gv, bv);
            if ((med > 0.0) != inside)
            {
                // Multi-channel median disagreed with authoritative winding:
                // check if flipping sign fixes it (overlapping contour), else fall back to true SDF.
                if (std::fabs(med) > 0.5 * range || true_mag < 0.75)
                {
                    rv = gv = bv = true_sd;
                }
                else
                {
                    rv = -rv;
                    gv = -gv;
                    bv = -bv;
                }
            }

            grid[static_cast<std::size_t>(row) * width + col] = {rv, gv, bv, true_sd};
        }
    }

    // Chlumsky bilinear artifact error-correction pass:
    // If two neighboring pixels have a sharp multi-channel clash across 0 without
    // a matching true-SDF crossing, snap the clashing pixel to its true SDF.
    std::vector<bool> artifact(grid.size(), false);
    const double clash_threshold = 0.5 * range;
    const auto is_clash = [&](const PixelSd& a, const PixelSd& b) -> bool {
        const double dr = std::fabs(a.r - b.r);
        const double dg = std::fabs(a.g - b.g);
        const double db = std::fabs(a.b - b.b);
        int jumps = 0;
        if (dr >= clash_threshold) ++jumps;
        if (dg >= clash_threshold) ++jumps;
        if (db >= clash_threshold) ++jumps;
        if (jumps < 2)
            return false;
        // Genuine diagonal edge can have large delta; only flag if median sign flips unexpectedly
        return (a.a > 0.0) == (b.a > 0.0) && std::fabs(a.a) > 0.25 && std::fabs(b.a) > 0.25;
    };

    for (unsigned int row = 0; row < height; ++row)
    {
        for (unsigned int col = 0; col < width; ++col)
        {
            const std::size_t idx = static_cast<std::size_t>(row) * width + col;
            const auto& cur = grid[idx];
            if ((col > 0 && is_clash(cur, grid[idx - 1])) ||
                (col + 1 < width && is_clash(cur, grid[idx + 1])) ||
                (row > 0 && is_clash(cur, grid[idx - width])) ||
                (row + 1 < height && is_clash(cur, grid[idx + width])))
            {
                artifact[idx] = true;
            }
        }
    }

    out.width = width;
    out.height = height;
    out.bearing_x = static_cast<float>(min_x);
    out.bearing_y = static_cast<float>(max_y);
    out.rgba.resize(static_cast<std::size_t>(width) * height * 4U);

    for (std::size_t i = 0; i < grid.size(); ++i)
    {
        const auto& px = grid[i];
        const double r = artifact[i] ? px.a : px.r;
        const double g = artifact[i] ? px.a : px.g;
        const double b = artifact[i] ? px.a : px.b;
        out.rgba[i * 4U + 0U] = pack_distance(r, range);
        out.rgba[i * 4U + 1U] = pack_distance(g, range);
        out.rgba[i * 4U + 2U] = pack_distance(b, range);
        out.rgba[i * 4U + 3U] = pack_distance(px.a, range);
    }
    return true;
}

} // namespace gcanvas::detail
