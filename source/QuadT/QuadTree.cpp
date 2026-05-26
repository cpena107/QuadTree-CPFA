#include "QuadTree.h"
#include <cmath>

/* ====================================================================
 * AABB helpers
 * ==================================================================== */

bool QuadTree::AABB::Contains(argos::CVector2 p) const {
    return p.GetX() >= center.GetX() - halfW &&
           p.GetX() <= center.GetX() + halfW &&
           p.GetY() >= center.GetY() - halfH &&
           p.GetY() <= center.GetY() + halfH;
}

bool QuadTree::AABB::Intersects(argos::CVector2 queryCenter, argos::Real radius) const {
    // Closest point on the AABB to the circle center:
    argos::Real cx = center.GetX();
    argos::Real cy = center.GetY();
    argos::Real qx = queryCenter.GetX();
    argos::Real qy = queryCenter.GetY();

    argos::Real nearestX = (qx < cx - halfW) ? cx - halfW : ((qx > cx + halfW) ? cx + halfW : qx);
    argos::Real nearestY = (qy < cy - halfH) ? cy - halfH : ((qy > cy + halfH) ? cy + halfH : qy);

    argos::Real dx = qx - nearestX;
    argos::Real dy = qy - nearestY;
    return (dx * dx + dy * dy) <= (radius * radius);
}

/* ====================================================================
 * QuadTree construction / destruction
 * ==================================================================== */

QuadTree::QuadTree(AABB boundary, size_t capacity)
    : m_Boundary(boundary),
      m_Capacity(capacity),
      m_nTotalPoints(0),
      m_bDivided(false),
      m_NE(nullptr), m_NW(nullptr),
      m_SE(nullptr), m_SW(nullptr)
{
    m_Points.reserve(capacity);
}

QuadTree::~QuadTree() {
    delete m_NE; delete m_NW;
    delete m_SE; delete m_SW;
}

/* ====================================================================
 * Insert
 * ==================================================================== */

bool QuadTree::Insert(argos::CVector2 point) {
    if (!m_Boundary.Contains(point)) {
        return false;
    }

    if (m_bDivided) {
        // Delegate to whichever child contains the point
        if (m_NE->Insert(point)) { m_nTotalPoints++; return true; }
        if (m_NW->Insert(point)) { m_nTotalPoints++; return true; }
        if (m_SE->Insert(point)) { m_nTotalPoints++; return true; }
        if (m_SW->Insert(point)) { m_nTotalPoints++; return true; }
        return false; // shouldn't happen for boundary points
    }

    if (m_Points.size() < m_Capacity) {
        m_Points.push_back(point);
        m_nTotalPoints++;
        return true;
    }

    // Over capacity — subdivide and redistribute
    Subdivide();

    // Move existing points into children
    for (const auto& p : m_Points) {
        m_NE->Insert(p);
        m_NW->Insert(p);
        m_SE->Insert(p);
        m_SW->Insert(p);
    }
    m_Points.clear();

    // Insert the new point
    if (m_NE->Insert(point)) { m_nTotalPoints++; return true; }
    if (m_NW->Insert(point)) { m_nTotalPoints++; return true; }
    if (m_SE->Insert(point)) { m_nTotalPoints++; return true; }
    if (m_SW->Insert(point)) { m_nTotalPoints++; return true; }
    return false;
}

/* ====================================================================
 * Subdivide
 * ==================================================================== */

void QuadTree::Subdivide() {
    argos::Real cx = m_Boundary.center.GetX();
    argos::Real cy = m_Boundary.center.GetY();
    argos::Real hw = m_Boundary.halfW / 2.0;
    argos::Real hh = m_Boundary.halfH / 2.0;

    m_NE = new QuadTree(AABB(argos::CVector2(cx + hw, cy + hh), hw, hh), m_Capacity);
    m_NW = new QuadTree(AABB(argos::CVector2(cx - hw, cy + hh), hw, hh), m_Capacity);
    m_SE = new QuadTree(AABB(argos::CVector2(cx + hw, cy - hh), hw, hh), m_Capacity);
    m_SW = new QuadTree(AABB(argos::CVector2(cx - hw, cy - hh), hw, hh), m_Capacity);
    m_bDivided = true;
}

/* ====================================================================
 * Query — collect all points within radius of center
 * ==================================================================== */

void QuadTree::Query(argos::CVector2 center, argos::Real radius,
                     std::vector<argos::CVector2>& results) const {
    if (!m_Boundary.Intersects(center, radius)) return;

    argos::Real r2 = radius * radius;

    if (!m_bDivided) {
        for (const auto& p : m_Points) {
            if ((p - center).SquareLength() <= r2) {
                results.push_back(p);
            }
        }
        return;
    }

    m_NE->Query(center, radius, results);
    m_NW->Query(center, radius, results);
    m_SE->Query(center, radius, results);
    m_SW->Query(center, radius, results);
}

/* ====================================================================
 * IsVisited — early-exit version
 * ==================================================================== */

bool QuadTree::IsVisited(argos::CVector2 pos, argos::Real threshold) const {
    if (!m_Boundary.Intersects(pos, threshold)) return false;

    argos::Real t2 = threshold * threshold;

    if (!m_bDivided) {
        for (const auto& p : m_Points) {
            if ((p - pos).SquareLength() <= t2) return true;
        }
        return false;
    }

    return m_NE->IsVisited(pos, threshold) ||
           m_NW->IsVisited(pos, threshold) ||
           m_SE->IsVisited(pos, threshold) ||
           m_SW->IsVisited(pos, threshold);
}

/* ====================================================================
 * Clear
 * ==================================================================== */

void QuadTree::Clear() {
    m_Points.clear();
    m_nTotalPoints = 0;
    if (m_bDivided) {
        delete m_NE; m_NE = nullptr;
        delete m_NW; m_NW = nullptr;
        delete m_SE; m_SE = nullptr;
        delete m_SW; m_SW = nullptr;
        m_bDivided = false;
    }
    m_Points.reserve(m_Capacity);
}
