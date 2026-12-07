/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

/*
 * Derived from box2d-lite:
 *
 * Copyright (c) 2006-2007 Erin Catto http://www.gphysics.com
 *
 * Permission to use, copy, modify, distribute and sell this software
 * and its documentation for any purpose is hereby granted without fee,
 * provided that the above copyright notice appear in all copies.
 * Erin Catto makes no representations about the suitability
 * of this software for any purpose.
 * It is provided "as is" without express or implied warranty.
 */

#pragma once

#include <array>       // for array
#include <cstdint>     // for uint8_t
#include <thud/body.h> // for Body
#include <thud/math.h> // for Vec2, Mat22, dot, abs_val
#include <utility>     // for swap

/****************************************************************************
 * Collide
 *
 * Contact points between two boxes, by the separating axis theorem. Two boxes
 * overlap when no face of either box has a gap along its normal. The face with
 * the least penetration is the reference face, and the edge of the other box
 * that faces it is clipped to the sides of the reference face, which leaves up
 * to two points.
 *
 *  Example:
 *
 *    thud::Body a; // 1x1, at (0, 0)
 *    thud::Body b;
 *    b.position = { 0.9f, 0.0f };
 *
 *    thud::Contacts contacts;
 *    thud::collide(contacts, a, b); // 2
 *
 *  Becomes:
 *
 *    contacts[0].normal     // (1, 0), from a to b
 *    contacts[0].separation // -0.1
 *
 ****************************************************************************/

namespace thud {

// Box vertices and edges:
//
//        ^ y
//        |
//        e1
//   v2 ------ v1
//    |        |
// e2 |        | e4  --> x
//    |        |
//   v3 ------ v4
//        e3

enum class Edge : std::uint8_t
{
    none,
    edge1,
    edge2,
    edge3,
    edge4
};

/**
 * @brief Edges of each box that meet at a contact point
 *
 * A contact with the same feature in the next step is the same contact, and
 * keeps its impulses.
 */
struct Feature
{
    Edge in_edge1{ Edge::none };
    Edge out_edge1{ Edge::none };
    Edge in_edge2{ Edge::none };
    Edge out_edge2{ Edge::none };
};

constexpr bool operator==(Feature const& a, Feature const& b)
{
    return a.in_edge1 == b.in_edge1 and a.out_edge1 == b.out_edge1 and
           a.in_edge2 == b.in_edge2 and a.out_edge2 == b.out_edge2;
}

/**
 * @brief Contact point between two bodies
 */
struct Contact
{
    // total impulse along the normal, and along the tangent from friction
    float pn{ 0.0f };
    float pt{ 0.0f };

    // gap between the bodies, negative when they overlap
    float separation{ 0.0f };

    // mass the solver moves along the normal and the tangent
    float mass_normal{ 0.0f };
    float mass_tangent{ 0.0f };

    // velocity that resolves the overlap
    float bias{ 0.0f };

    Feature feature;

    Vec2 position;
    // direction from the first body to the second
    Vec2 normal;
};

// two boxes touch at two points at most
using Contacts = std::array<Contact, 2>;

namespace detail {

enum class Axis : std::uint8_t
{
    face_a_x,
    face_a_y,
    face_b_x,
    face_b_y
};

struct Clip_Vertex
{
    Vec2 v;
    Feature feature;
};

/**
 * @brief Swap the edges of the first and second box
 */
inline void flip(Feature& feature)
{
    std::swap(feature.in_edge1, feature.in_edge2);
    std::swap(feature.out_edge1, feature.out_edge2);
}

/**
 * @brief Clip a segment to the side of a line, and get the number of points
 * left
 *
 * A point is kept when `dot(normal, point) <= offset`. A segment that crosses
 * the line is cut where they meet, and that point is labeled with `clip_edge`.
 */
inline int clip_segment_to_line(Clip_Vertex v_out[2],
    Clip_Vertex const v_in[2],
    Vec2 const& normal,
    float offset,
    Edge clip_edge)
{
    int num_out = 0;

    float distance0 = dot(normal, v_in[0].v) - offset;
    float distance1 = dot(normal, v_in[1].v) - offset;

    if (distance0 <= 0.0f)
        v_out[num_out++] = v_in[0];
    if (distance1 <= 0.0f)
        v_out[num_out++] = v_in[1];

    // the points are on opposite sides
    if (num_out == 1 and distance0 * distance1 < 0.0f) {
        float interp = distance0 / (distance0 - distance1);
        v_out[num_out].v = v_in[0].v + interp * (v_in[1].v - v_in[0].v);
        if (distance0 > 0.0f) {
            v_out[num_out].feature = v_in[0].feature;
            v_out[num_out].feature.in_edge1 = clip_edge;
            v_out[num_out].feature.in_edge2 = Edge::none;
        } else {
            v_out[num_out].feature = v_in[1].feature;
            v_out[num_out].feature.out_edge1 = clip_edge;
            v_out[num_out].feature.out_edge2 = Edge::none;
        }
        ++num_out;
    }

    return num_out;
}

/**
 * @brief Compute the edge of a box that faces the reference face the most
 *
 * The box has half-extents `h`, and `normal` is the normal of the reference
 * face.
 */
inline void compute_incident_edge(Clip_Vertex c[2],
    Vec2 const& h,
    Vec2 const& pos,
    Mat22 const& rot,
    Vec2 const& normal)
{
    Mat22 rot_t = rot.transpose();
    Vec2 n = -(rot_t * normal);
    Vec2 n_abs = abs_val(n);

    if (n_abs.x > n_abs.y) {
        if (sign(n.x) > 0.0f) {
            c[0].v.set(h.x, -h.y);
            c[0].feature.in_edge2 = Edge::edge3;
            c[0].feature.out_edge2 = Edge::edge4;

            c[1].v.set(h.x, h.y);
            c[1].feature.in_edge2 = Edge::edge4;
            c[1].feature.out_edge2 = Edge::edge1;
        } else {
            c[0].v.set(-h.x, h.y);
            c[0].feature.in_edge2 = Edge::edge1;
            c[0].feature.out_edge2 = Edge::edge2;

            c[1].v.set(-h.x, -h.y);
            c[1].feature.in_edge2 = Edge::edge2;
            c[1].feature.out_edge2 = Edge::edge3;
        }
    } else {
        if (sign(n.y) > 0.0f) {
            c[0].v.set(h.x, h.y);
            c[0].feature.in_edge2 = Edge::edge4;
            c[0].feature.out_edge2 = Edge::edge1;

            c[1].v.set(-h.x, h.y);
            c[1].feature.in_edge2 = Edge::edge1;
            c[1].feature.out_edge2 = Edge::edge2;
        } else {
            c[0].v.set(-h.x, -h.y);
            c[0].feature.in_edge2 = Edge::edge2;
            c[0].feature.out_edge2 = Edge::edge3;

            c[1].v.set(h.x, -h.y);
            c[1].feature.in_edge2 = Edge::edge3;
            c[1].feature.out_edge2 = Edge::edge4;
        }
    }

    c[0].v = pos + rot * c[0].v;
    c[1].v = pos + rot * c[1].v;
}

} // namespace detail

/**
 * @brief Compute the contact points of two boxes, and get the number of points
 *
 * The gap along each axis of a box is computed in the frame of that box:
 *
 *   face_a = |d_a| - h_a - |C| * h_b
 *   face_b = |d_b| - |C^T| * h_a - h_b
 *
 *   d_a = rot_a^T * (pos_b - pos_a)
 *   d_b = rot_b^T * (pos_b - pos_a)
 *   C   = rot_a^T * rot_b
 *
 * Note: a tolerance favors the first of two faces with close to the same
 * penetration, which keeps the contacts steady between steps
 */
inline int collide(Contacts& contacts, Body const& a, Body const& b)
{
    Vec2 h_a = 0.5f * a.shape.width();
    Vec2 h_b = 0.5f * b.shape.width();

    Vec2 pos_a = a.position;
    Vec2 pos_b = b.position;

    Mat22 rot_a(a.rotation);
    Mat22 rot_b(b.rotation);

    Mat22 rot_at = rot_a.transpose();
    Mat22 rot_bt = rot_b.transpose();

    Vec2 dp = pos_b - pos_a;
    Vec2 d_a = rot_at * dp;
    Vec2 d_b = rot_bt * dp;

    Mat22 C = rot_at * rot_b;
    Mat22 abs_c = abs_val(C);
    Mat22 abs_ct = abs_c.transpose();

    // faces of box A
    Vec2 face_a = abs_val(d_a) - h_a - abs_c * h_b;
    if (face_a.x > 0.0f or face_a.y > 0.0f)
        return 0;

    // faces of box B
    Vec2 face_b = abs_val(d_b) - abs_ct * h_a - h_b;
    if (face_b.x > 0.0f or face_b.y > 0.0f)
        return 0;

    // axis with the least penetration
    using detail::Axis;

    Axis axis = Axis::face_a_x;
    float separation = face_a.x;
    Vec2 normal = d_a.x > 0.0f ? rot_a.col1 : -rot_a.col1;

    constexpr float k_relative_tolerance = 0.95f;
    constexpr float k_absolute_tolerance = 0.01f;

    if (face_a.y >
        k_relative_tolerance * separation + k_absolute_tolerance * h_a.y) {
        axis = Axis::face_a_y;
        separation = face_a.y;
        normal = d_a.y > 0.0f ? rot_a.col2 : -rot_a.col2;
    }

    // faces of box B
    if (face_b.x >
        k_relative_tolerance * separation + k_absolute_tolerance * h_b.x) {
        axis = Axis::face_b_x;
        separation = face_b.x;
        normal = d_b.x > 0.0f ? rot_b.col1 : -rot_b.col1;
    }

    if (face_b.y >
        k_relative_tolerance * separation + k_absolute_tolerance * h_b.y) {
        axis = Axis::face_b_y;
        normal = d_b.y > 0.0f ? rot_b.col2 : -rot_b.col2;
    }

    // reference face and its side planes
    Vec2 front_normal;
    Vec2 side_normal;
    detail::Clip_Vertex incident_edge[2];
    float front = 0.0f;
    float neg_side = 0.0f;
    float pos_side = 0.0f;
    Edge neg_edge = Edge::none;
    Edge pos_edge = Edge::none;

    switch (axis) {
        case Axis::face_a_x: {
            front_normal = normal;
            front = dot(pos_a, front_normal) + h_a.x;
            side_normal = rot_a.col2;
            float side = dot(pos_a, side_normal);
            neg_side = -side + h_a.y;
            pos_side = side + h_a.y;
            neg_edge = Edge::edge3;
            pos_edge = Edge::edge1;
            detail::compute_incident_edge(
                incident_edge, h_b, pos_b, rot_b, front_normal);
        } break;

        case Axis::face_a_y: {
            front_normal = normal;
            front = dot(pos_a, front_normal) + h_a.y;
            side_normal = rot_a.col1;
            float side = dot(pos_a, side_normal);
            neg_side = -side + h_a.x;
            pos_side = side + h_a.x;
            neg_edge = Edge::edge2;
            pos_edge = Edge::edge4;
            detail::compute_incident_edge(
                incident_edge, h_b, pos_b, rot_b, front_normal);
        } break;

        case Axis::face_b_x: {
            front_normal = -normal;
            front = dot(pos_b, front_normal) + h_b.x;
            side_normal = rot_b.col2;
            float side = dot(pos_b, side_normal);
            neg_side = -side + h_b.y;
            pos_side = side + h_b.y;
            neg_edge = Edge::edge3;
            pos_edge = Edge::edge1;
            detail::compute_incident_edge(
                incident_edge, h_a, pos_a, rot_a, front_normal);
        } break;

        case Axis::face_b_y: {
            front_normal = -normal;
            front = dot(pos_b, front_normal) + h_b.y;
            side_normal = rot_b.col1;
            float side = dot(pos_b, side_normal);
            neg_side = -side + h_b.x;
            pos_side = side + h_b.x;
            neg_edge = Edge::edge2;
            pos_edge = Edge::edge4;
            detail::compute_incident_edge(
                incident_edge, h_a, pos_a, rot_a, front_normal);
        } break;
    }

    // clip the incident edge to the side planes
    detail::Clip_Vertex clip_points1[2];
    detail::Clip_Vertex clip_points2[2];
    int np = detail::clip_segment_to_line(
        clip_points1, incident_edge, -side_normal, neg_side, neg_edge);

    if (np < 2)
        return 0;

    np = detail::clip_segment_to_line(
        clip_points2, clip_points1, side_normal, pos_side, pos_edge);

    if (np < 2)
        return 0;

    // keep the points behind the reference face
    int num_contacts = 0;
    for (int i = 0; i < 2; ++i) {
        float c_separation = dot(front_normal, clip_points2[i].v) - front;

        if (c_separation <= 0) {
            contacts[num_contacts].separation = c_separation;
            contacts[num_contacts].normal = normal;
            // slide the point to the reference face
            contacts[num_contacts].position =
                clip_points2[i].v - c_separation * front_normal;
            contacts[num_contacts].feature = clip_points2[i].feature;
            if (axis == Axis::face_b_x or axis == Axis::face_b_y)
                detail::flip(contacts[num_contacts].feature);
            ++num_contacts;
        }
    }

    return num_contacts;
}

} // namespace thud
