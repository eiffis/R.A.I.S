#pragma once
// Détection de frontières, sans dépendance ROS (donc testable seule).
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace frontier {

struct Point { double x; double y; };

struct Grid {
    int width;
    int height;
    double resolution;
    Point origin;
    const std::vector<int8_t> &data; // -1 inconnu, 0 libre, 100 mur
};

struct Params {
    std::size_t minClusterSize = 8;   // ignore le bruit (quelques cellules isolées)
    double minDistance = 0.5;         // m
    double blacklistRadius = 0.75;    // m
};

// Cellule libre, voisine d'une cellule inconnue et d'aucun mur.
inline bool isFrontierCell(const Grid &g, int x, int y)
{
    if (x < 1 || y < 1 || x >= g.width - 1 || y >= g.height - 1) return false;
    const int i = y * g.width + x;
    if (g.data[i] != 0) return false;
    bool unknown = false;
    for (int n : {i - 1, i + 1, i - g.width, i + g.width}) {
        if (g.data[n] == 100) return false;
        if (g.data[n] == -1) unknown = true;
    }
    return unknown;
}

// Regroupe les cellules de frontière voisines et renvoie un point du groupe
// le plus proche du robot qui n'est pas sur la liste noire.
inline std::optional<Point> findFrontier(const Grid &g, Point robot,
                                         const std::vector<Point> &blacklist,
                                         const Params &p = {})
{
    if (g.width < 3 || g.height < 3 ||
        g.data.size() < static_cast<std::size_t>(g.width) * g.height) return std::nullopt;

    auto world = [&g](int i) {
        return Point{g.origin.x + (i % g.width + 0.5) * g.resolution,
                     g.origin.y + (i / g.width + 0.5) * g.resolution};
    };

    std::vector<bool> seen(g.data.size(), false);
    std::optional<Point> best;
    double bestDistance = std::numeric_limits<double>::max();

    for (int y = 1; y < g.height - 1; ++y) {
        for (int x = 1; x < g.width - 1; ++x) {
            const int start = y * g.width + x;
            if (seen[start] || !isFrontierCell(g, x, y)) continue;

            std::vector<int> cluster{start};
            seen[start] = true;
            for (std::size_t k = 0; k < cluster.size(); ++k) {
                const int cx = cluster[k] % g.width;
                const int cy = cluster[k] / g.width;
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (!isFrontierCell(g, cx + dx, cy + dy)) continue;
                        const int n = (cy + dy) * g.width + (cx + dx);
                        if (seen[n]) continue;
                        seen[n] = true;
                        cluster.push_back(n);
                    }
                }
            }
            if (cluster.size() < p.minClusterSize) continue;

            Point centre{0.0, 0.0};
            for (int i : cluster) { centre.x += world(i).x; centre.y += world(i).y; }
            centre.x /= cluster.size();
            centre.y /= cluster.size();

            // Le centre peut tomber dans un mur ou l'inconnu : on prend la cellule la plus proche.
            Point target = world(cluster.front());
            for (int i : cluster) {
                const Point w = world(i);
                if (std::hypot(w.x - centre.x, w.y - centre.y) <
                    std::hypot(target.x - centre.x, target.y - centre.y)) target = w;
            }

            bool banned = false;
            for (const Point &b : blacklist) {
                if (std::hypot(target.x - b.x, target.y - b.y) < p.blacklistRadius) banned = true;
            }
            const double d = std::hypot(target.x - robot.x, target.y - robot.y);
            if (!banned && d > p.minDistance && d < bestDistance) {
                bestDistance = d;
                best = target;
            }
        }
    }
    return best;
}

} // namespace frontier
