#ifndef QUADTREE_H
#define QUADTREE_H

#include <argos3/core/utility/math/vector2.h>
#include <vector>

/**
 * A simple 2-D point quadtree storing CVector2 points within an
 * axis-aligned bounding box (AABB).  The tree subdivides once a node
 * accumulates more than `capacity` points.
 *
 * Used by QuadT_loop_functions to maintain a shared visited-location
 * map that is rebuilt every 5 simulation seconds from waypoints
 * deposited by returning robots.
 */
class QuadTree {
public:

    /* -------------------------------------------------------------- */
    /*  Axis-aligned bounding box                                      */
    /* -------------------------------------------------------------- */
    struct AABB {
        argos::CVector2 center;
        argos::Real     halfW;  ///< half-extent along X
        argos::Real     halfH;  ///< half-extent along Y

        AABB() : halfW(0.0), halfH(0.0) {}
        AABB(argos::CVector2 c, argos::Real hw, argos::Real hh)
            : center(c), halfW(hw), halfH(hh) {}

        /// True if point p is strictly inside (or on the edge of) this box.
        bool Contains(argos::CVector2 p) const;

        /// True if a circle (queryCenter, radius) overlaps this box.
        bool Intersects(argos::CVector2 queryCenter, argos::Real radius) const;
    };

    /* -------------------------------------------------------------- */
    /*  Construction / destruction                                     */
    /* -------------------------------------------------------------- */

    /**
     * @param boundary  The 2-D region covered by this node.
     * @param capacity  Max points before the node subdivides (default 8).
     */
    explicit QuadTree(AABB boundary, size_t capacity = 8);
    ~QuadTree();

    /* -------------------------------------------------------------- */
    /*  Public interface                                               */
    /* -------------------------------------------------------------- */

    /**
     * Insert a point.  Returns false if the point is outside this node's
     * boundary (should never happen for the root).
     */
    bool Insert(argos::CVector2 point);

    /**
     * Return all stored points within `radius` of `center`.
     */
    void Query(argos::CVector2 center, argos::Real radius,
               std::vector<argos::CVector2>& results) const;

    /**
     * Returns true if at least one stored point lies within `threshold`
     * of `pos` — a fast early-exit version of Query.
     */
    bool IsVisited(argos::CVector2 pos, argos::Real threshold) const;

    /// Remove all points and collapse the tree back to a single node.
    void Clear();

    /// Total number of points currently stored.
    size_t Size() const { return m_nTotalPoints; }

private:

    void Subdivide();

    AABB                         m_Boundary;
    size_t                       m_Capacity;
    std::vector<argos::CVector2> m_Points;       ///< Points at this node (before subdivision)
    size_t                       m_nTotalPoints; ///< Cumulative count incl. children
    bool                         m_bDivided;

    QuadTree* m_NE;
    QuadTree* m_NW;
    QuadTree* m_SE;
    QuadTree* m_SW;
};

#endif /* QUADTREE_H */
