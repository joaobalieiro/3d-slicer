#include "SupportCollection.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <array>
#include <vector>

namespace slicer::scene
{
    namespace
    {
        using V = math::Vector3;
        using Box = geometry::AABB;
        using Path = Support::Approach;

        // Two shaft radii of straight stock leave room for a
        // right-angle miter without cutting either taper.
        std::vector<V> spatialJoints(
            const SupportAxis& ends, const SupportAnchor& anchor,
            const ObjectState& object, const SupportProfile& p)
        {
            const auto outward = anchor.worldNormal(object);
            if (!outward)
            {
                throw std::overflow_error("Invalid contact normal.");
            }

            const double lead = 2 * p.shaftRadius;
            auto joints = p.bends;
            joints.insert(joints.begin(), V{
                ends.base.x, ends.base.y,
                p.footHeight + p.footTaperHeight + lead
            });
            joints.push_back(math::add(ends.contact, math::scale(
                *outward, p.tipHeight + p.tipTaperHeight + lead
            )));
            return joints;
        }

        // =====================================================
        // BROAD-PHASE REJECTION
        // =====================================================

        bool apart(const Box& a, const Box& b)
        {
            return a.maximum.x < b.minimum.x ||
                   b.maximum.x < a.minimum.x ||
                   a.maximum.y < b.minimum.y ||
                   b.maximum.y < a.minimum.y ||
                   a.maximum.z < b.minimum.z ||
                   b.maximum.z < a.minimum.z;
        }

        struct Plane
        {
            V point;
            V normal;
        };

        // =====================================================
        // CONVEX POLYGON CLIPPING
        // =====================================================

        // Clip a convex polygon against the inward half-space.
        // Keep tangencies and snap only roundoff-sized distances.
        void clip(
            std::vector<V>& poly,
            std::vector<V>& out,
            const Plane& plane,
            double eps
        )
        {
            const auto distance = [&](V p)
            {
                const double d = math::dot(
                    math::subtract(p, plane.point),
                    plane.normal
                );

                if (!std::isfinite(d))
                {
                    throw std::overflow_error(
                        "Invalid clipping distance."
                    );
                }

                return std::abs(d) <= eps
                    ? 0.0
                    : d;
            };

            out.clear();

            auto a = poly.back();

            double da = distance(a);

            for (auto b : poly)
            {
                const double db = distance(b);

                // An edge crossing the clipping plane
                // contributes one intersection vertex.
                if ((da < 0 && db > 0) ||
                    (da > 0 && db < 0))
                {
                    const double s = (std::max)(
                        std::abs(da),
                        std::abs(db)
                    );

                    // Scaling avoids overflow in da - db.
                    const double t =
                        (da / s) / (da / s - db / s);

                    out.push_back({
                        std::lerp(a.x, b.x, t),
                        std::lerp(a.y, b.y, t),
                        std::lerp(a.z, b.z, t)
                    });
                }

                if (db <= 0)
                {
                    out.push_back(b);
                }

                a = b;
                da = db;
            }

            poly.swap(out);
        }

        // =====================================================
        // INTENTIONAL CONTACT REGION
        // =====================================================

        struct Contact
        {
            V normal;
            double radius;
        };

        // =====================================================
        // TRIANGLE AGAINST PROFILED SUPPORT
        // =====================================================

        // Two cap centers, then K vertices and
        // 2*K faces per angular column.
        bool intersects(
            const SupportResult& body,
            std::size_t sides,
            const geometry::Mesh& mesh,
            const math::Matrix4* model = nullptr,
            const Contact* allowed = nullptr,
            bool self = false,
            const geometry::FaceTree* tree = nullptr
        )
        {
            const auto& solid = *body.mesh;

            const auto& v = solid.vertices();

            const auto& box = body.bounds;

            const auto& lo = box.minimum;
            const auto& hi = box.maximum;

            // Scale-dependent numerical tolerance.
            // This is not a physical printing clearance.
            const double eps =
                128 * std::numeric_limits<double>::epsilon() *
                (std::max)({
                    std::abs(lo.x),
                    std::abs(lo.y),
                    std::abs(hi.x),
                    std::abs(hi.y),
                    hi.z
                });

            const auto rings = solid.faceCount() / 2 / sides;
            std::vector<std::vector<Plane>> bands(rings - 1);
            std::vector<Box> boxes;

            // Sample well-separated vertices in ring order.
            const auto cap = [&](std::size_t j)
            {
                const auto a = v[2 + j];
                const auto stride = rings * (sides / 3);
                const auto n = math::normalize(math::cross(
                    math::subtract(v[2 + j + stride], a),
                    math::subtract(v[2 + j + 2 * stride], a)
                ));
                if (!n)
                {
                    throw std::overflow_error("Invalid section plane.");
                }
                return *n;
            };

            for (std::size_t j = 0; j < bands.size(); ++j)
            {
                auto& planes = bands[j];
                planes.push_back({v[2 + j], math::scale(cap(j), -1)});
                planes.push_back({v[3 + j], cap(j + 1)});
                boxes.push_back({v[2 + j], v[2 + j]});

                // One outward plane for each lateral side.
                for (
                    std::size_t i = 0;
                    i < sides;
                    ++i
                )
                {
                    boxes.back().include(v[2 + rings * i + j]);
                    boxes.back().include(v[3 + rings * i + j]);

                    const auto f =
                        2 * (rings * i + 1 + j);

                    planes.push_back({
                        v[2 + rings * i + j],
                        geometry::faceUnitNormal(
                            solid,
                            f
                        ).value()
                    });
                }
            }

            // Reuse temporary storage across triangles.
            std::vector<V> poly;
            std::vector<V> out;

            const auto overlaps = [&](const Box& local)
            {
                if (!model) return !apart(local, box);

                // Affine extrema occur at corners. Use the same transform
                // as the exact tests, including for a rotated/scaled pose.
                // A synthetic corner can overflow even if all vertices fit.
                try
                {
                    const auto a = local.minimum;
                    const auto b = local.maximum;
                    const auto p = math::transformPoint(*model, a);
                    Box world{p, p};
                    for (unsigned mask = 1; mask < 8; ++mask)
                    {
                        world.include(math::transformPoint(*model, {
                            mask & 1u ? b.x : a.x,
                            mask & 2u ? b.y : a.y,
                            mask & 4u ? b.z : a.z
                        }));
                    }
                    return !apart(world, box);
                }
                catch (const std::overflow_error&)
                {
                    return true;
                }
            };

            const auto test = [&](std::size_t faceId)
            {
                const auto& face = mesh.faces()[faceId];
                const auto point = [&](std::size_t k)
                {
                    const auto p =
                        mesh.vertices()[face.indices[k]];

                    return model
                        ? math::transformPoint(*model, p)
                        : p;
                };

                const V a = point(0);
                const V b = point(1);
                const V c = point(2);

                Box bounds{a, a};

                bounds.include(b);
                bounds.include(c);

                // Reject distant triangles before performing
                // any polygon clipping.
                if (apart(box, bounds))
                {
                    return false;
                }

                for (
                    std::size_t j = 0;
                    j < bands.size();
                    ++j
                )
                {
                    if (apart(boxes[j], bounds))
                    {
                        continue;
                    }

                    if (self)
                    {
                        // Per angular column, the two caps precede
                        // the paired triangles of each lateral band.
                        const auto index = faceId % (2 * rings);
                        const auto band = index == 0 ? 0 :
                            index == 1 ? rings - 2 : index / 2 - 1;
                        if (j <= band + 1 && band <= j + 1)
                        {
                            continue;
                        }
                    }

                    poly = {a, b, c};

                    for (const auto& plane : bands[j])
                    {
                        clip(poly, out, plane, eps);

                        if (poly.empty())
                        {
                            break;
                        }
                    }

                    if (poly.empty())
                    {
                        continue;
                    }

                    // Only the terminal band may touch
                    // the anchor plane inside a disk bounded
                    // by the tip diagonal.
                    if (!allowed || j + 1 != bands.size())
                    {
                        return true;
                    }

                    // The allowed disk is convex. Every
                    // resulting vertex must lie inside it.
                    for (auto p : poly)
                    {
                        const auto d = math::subtract(
                            p,
                            v[1]
                        );

                        if (
                            math::norm(d) >
                                allowed->radius + eps ||
                            std::abs(
                                math::dot(d, allowed->normal)
                            ) > eps
                        )
                        {
                            return true;
                        }
                    }
                }
                return false;
            };
            return geometry::FaceTree::visit(mesh, tree, overlaps, test);
        }
    }

    // =========================================================
    // SPATIAL PROFILE
    // =========================================================

    geometry::Mesh spatialBody(
        const SupportAxis& axis, const SupportAnchor& anchor,
        const ObjectState& object, const SupportProfile& p)
    {
        const double foot = p.footHeight + p.footTaperHeight;
        const double tip = p.tipHeight + p.tipTaperHeight;
        if (!(p.footHeight > 0 && foot > p.footHeight &&
              p.tipHeight > 0 && tip > p.tipHeight &&
              std::isfinite(foot) && std::isfinite(tip) &&
              p.validBends(axis.contact.z)))
        {
            throw std::invalid_argument("Invalid spatial profile.");
        }

        const auto joints = spatialJoints(axis, anchor, object, p);
        const auto n = math::normalize(
            math::subtract(joints.back(), axis.contact)
        );
        if (!n)
        {
            throw std::domain_error("Collapsed tip.");
        }

        const auto b = axis.base;
        const auto t = axis.contact;
        std::vector<geometry::ProfileRing> rings{
            {b, p.footRadius},
            {{b.x, b.y, p.footHeight}, p.footRadius},
            {{b.x, b.y, foot}, p.shaftRadius}
        };
        for (const auto& q : joints)
        {
            rings.push_back({q, p.shaftRadius});
        }
        rings.push_back({math::add(t, math::scale(*n, tip)), p.shaftRadius});
        rings.push_back({math::add(t, math::scale(*n, p.tipHeight)), p.tipRadius});
        rings.push_back({t, p.tipRadius});

        return geometry::makeRingMesh(
            rings, p.segments, geometry::RingPlane::Mitered
        );
    }

    // =========================================================
    // SUPPORT AGAINST IMPORTED MODEL
    // =========================================================

    Path Support::clearance(
        const ObjectState& object,
        const SceneState& scene
    ) const
    {
        const auto body = evaluate(object, scene);

        if (!body.ready())
        {
            return Path::Invalid;
        }

        const auto path = approach(object, scene);

        if (path != Path::Clear)
        {
            return path;
        }

        // The current owner and placement have already
        // been validated by approach().
        if (m_trace->solid)
        {
            return *m_trace->solid;
        }

        try
        {
            if (m_profile.spatial && intersects(
                    body, m_profile.segments, *body.mesh, nullptr, nullptr, true))
            {
                m_trace->solid = Path::SelfHit;
                return Path::SelfHit;
            }

            const auto& t = object.transform();
            const auto normal = m_anchor.worldNormal(object);

            if (!normal)
            {
                return Path::Invalid;
            }

            const Contact tip{
                *normal,
                std::hypot(
                    m_profile.tipRadius,
                    m_profile.tipHeight
                )
            };

            m_trace->solid = intersects(
                body,
                m_profile.segments,
                object.mesh(),
                &t.modelMatrix(),
                &tip, false, object.faceTree()
            )
                ? Path::ModelHit
                : Path::Clear;
        }
        catch (const std::overflow_error&)
        {
            return Path::Invalid;
        }

        return *m_trace->solid;
    }

    // =========================================================
    // SUPPORT AGAINST OTHER SUPPORTS
    // =========================================================

    Path SupportCollection::check(
        const Support& draft,
        const ObjectState& object,
        const SceneState& scene,
        std::optional<SupportId> ignore
    ) const
    {
        const auto path = draft.clearance(
            object,
            scene
        );

        if (path != Path::Clear)
        {
            return path;
        }

        const auto body = draft.evaluate(
            object,
            scene
        );

        for (const auto& [id, other] : m_items)
        {
            // An edited support must not collide
            // with its own committed definition.
            if (id == ignore)
            {
                continue;
            }

            const auto peer = other.evaluate(
                object,
                scene
            );

            if (!peer.ready() ||
                apart(body.bounds, peer.bounds) ||
                other.clearance(object, scene) != Path::Clear)
            {
                continue;
            }

            // Both solids start at Z = 0.
            // Their closed bottom caps also detect
            // containment without a side crossing.
            try
            {
                if (intersects(
                        body,
                        draft.profile().segments,
                        *peer.mesh
                    ))
                {
                    return Path::PeerHit;
                }
            }
            catch (const std::overflow_error&)
            {
                return Path::Invalid;
            }
        }

        return Path::Clear;
    }

    // =========================================================
    // COMMITTED COLLISION STATUS
    // =========================================================

    Path SupportCollection::status(
        SupportId id,
        const ObjectState& object,
        const SceneState& scene
    ) const
    {
        const auto it = m_items.find(id);

        if (it == m_items.end() ||
            !scene.printVolume())
        {
            return Path::Invalid;
        }

        const auto& model =
            object.transform().modelMatrix();

        const auto size =
            scene.printVolume()->dimensions();

        // Invalidate collection-level decisions when the
        // owner, pose or print limits change.
        if (
            m_owner != object.identity() ||
            m_model.elements() != model.elements() ||
            m_size.x != size.x ||
            m_size.y != size.y ||
            m_size.z != size.z
        )
        {
            m_status.clear();

            m_owner = object.identity();
            m_model = model;
            m_size = size;
        }

        const auto found = m_status.find(id);

        if (found != m_status.end())
        {
            return found->second;
        }

        const auto path = check(
            it->second,
            object,
            scene,
            id
        );

        m_status.emplace(id, path);

        return path;
    }
    // =========================================================
    // MANUAL SUPPORT ROUTE SUGGESTION
    // =========================================================

    std::optional<Support> SupportCollection::suggest(
        const Support& seed,
        const ObjectState& object,
        const SceneState& scene,
        std::optional<SupportId> ignore
    ) const
    {
        const auto& anchor = seed.anchor();

        const auto point = anchor.worldPoint(object);

        if (!point || !scene.printVolume())
        {
            return std::nullopt;
        }

        auto p = seed.profile();

        p.bends.clear();

        const double low =
            p.footHeight + p.footTaperHeight;

        const double high =
            point->z - p.tipHeight - p.tipTaperHeight;

        if (!(low > 0 &&
              (p.spatial || low < high) &&
              p.tipHeight > 0 &&
              p.tipTaperHeight > 0 &&
              p.tipRadius > 0 &&
              p.shaftRadius > p.tipRadius &&
              p.footRadius > p.shaftRadius &&
              std::isfinite(p.footRadius) &&
              p.segments >= 3))
        {
            return std::nullopt;
        }

        // =====================================================
        // WORLD-SPACE SURFACE NORMAL
        // =====================================================

        const auto unit = anchor.worldNormal(object);
        if (!unit)
        {
            return std::nullopt;
        }

        const double angle = (unit->x == 0 && unit->y == 0)
            ? 0 : std::atan2(unit->y, unit->x);

        // =====================================================
        // INITIAL JOINT HEIGHT AND SEARCH DISTANCE
        // =====================================================

        const double reach = p.tipHeight + p.tipTaperHeight + 2 * p.shaftRadius;
        const double z = p.spatial
            ? point->z + reach * unit->z
            : high - (std::min)(
                p.tipHeight,
                (high - low) / 2
            );

        const double slope = (std::max)(
            p.tipRadius / p.tipHeight,
            p.shaftRadius /
                (p.tipHeight + p.tipTaperHeight)
        );

        const double step = (std::max)(
            p.footRadius,
            p.spatial ? reach + p.shaftRadius : (point->z - z) * slope
        );

        // =====================================================
        // DETERMINISTIC CANDIDATE SEARCH
        // =====================================================

        // Try the outward direction first, then rotate
        // to either side before increasing the distance.
        for (double factor : {1.5, 3.0, 6.0})
        {
            for (int i : {0, 1, -1, 2, -2, 3, -3, 4})
            {
                const double a =
                    angle + i * std::numbers::pi / 4;

                const double x =
                    point->x +
                    factor * step * std::cos(a);

                const double y =
                    point->y +
                    factor * step * std::sin(a);

                if (!std::isfinite(x) ||
                    !std::isfinite(y))
                {
                    continue;
                }

                auto base = seed.base();

                // Preserve a manually positioned foot.
                // Otherwise place it under the candidate joint.
                if (std::holds_alternative<ProjectedBase>(base))
                {
                    base = FixedBase{x, y};
                }

                p.bends = {{x, y, z}};

                Support candidate(
                    anchor,
                    base,
                    p
                );

                // The candidate must pass the same checks
                // as a manually constructed support.
                if (check(
                        candidate,
                        object,
                        scene,
                        ignore
                    ) == Path::Clear)
                {
                    return candidate;
                }
            }
        }

        return std::nullopt;
    }

    Support::Approach Support::approach(
        const ObjectState& object, const SceneState& scene) const
    {
        const auto placement = evaluateSupportBase(
            m_anchor, object, m_base, m_profile.footRadius, scene
        );

        if (!placement.ready())
        {
            return Approach::Invalid;
        }

        // Placement checks ownership and current print limits first.
        // Rotation can move a different face across an unchanged axis.
        const auto& model = object.transform().modelMatrix();

        if (m_trace &&
            m_trace->model.elements() == model.elements())
        {
            return m_trace->path;
        }

        try
        {
            m_trace = TraceCache{
                model,
                trace(object, *placement.axis)
            };
        }
        catch (const std::overflow_error&)
        {
            m_trace = TraceCache{
                model,
                Approach::Invalid
            };
        }

        return m_trace->path;
    }

    Support::Approach Support::trace(
        const ObjectState& object,
        const SupportAxis& ends
    ) const
    {
        if (!m_profile.validBends(ends.contact.z))
        {
            return Approach::Invalid;
        }

        // =====================================================
        // INTERMEDIATE SEGMENTS
        // =====================================================

        auto start = ends.base;

        const auto spatial = m_profile.spatial
            ? spatialJoints(ends, m_anchor, object, m_profile)
            : std::vector<V>{};

        for (const auto& bend : (m_profile.spatial ? spatial : m_profile.bends))
        {
            const auto delta = math::subtract(
                bend,
                start
            );

            const auto dir = math::normalize(delta);

            const double length = math::norm(delta);

            if (!dir || !std::isfinite(length))
            {
                return Approach::Invalid;
            }

            const auto hit = [&](
                V origin,
                V direction
            )
            {
                return geometry::pickFace(
                    object.mesh(),
                    object.transform().inverseMatrix(),
                    {origin, direction, length},
                    &object.localBounds(), {}, object.faceTree()
                ).has_value();
            };

            // Internal joints are not permitted
            // to enter the imported geometry.
            if (hit(start, *dir) ||
                hit(bend, math::scale(*dir, -1)))
            {
                return Approach::Blocked;
            }

            start = bend;
        }

        // =====================================================
        // FINAL APPROACH TO THE CONTACT
        // =====================================================

        // Only the last segment approaches the selected face.
        const SupportAxis axis{
            start,
            ends.contact,
            math::norm(
                math::subtract(ends.contact, start)
            )
        };

        const auto direction = math::normalize(
            math::subtract(axis.contact, axis.base)
        );

        const auto& inv = object.transform().inverseMatrix();
        const auto& mesh = object.mesh();

        const auto normal = geometry::faceUnitNormal(
            mesh, m_anchor.faceIndex()
        );

        if (!direction || !normal)
        {
            return Approach::Invalid;
        }

        // Transform the ray, keeping the face normal
        // in local coordinates.
        const auto local = math::normalize(
            math::transformDirection(inv, *direction)
        );

        constexpr double eps =
            64.0 * std::numeric_limits<double>::epsilon();

        if (!local || math::dot(*normal, *local) >= -eps)
        {
            return Approach::WrongSide;
        }

        // Trim only a scale-dependent rounding interval
        // at the intended contact.
        const auto& p = axis.contact;

        const double scale = (std::max)({
            axis.length,
            std::abs(p.x),
            std::abs(p.y),
            std::abs(p.z)
        });

        const double limit = axis.length - eps * scale;

        if (!(limit > 0.0 && limit < axis.length))
        {
            return Approach::Invalid;
        }

        // The picker culls back faces. Trace both ways
        // over the same segment.
        const auto last = math::add(
            axis.base,
            math::scale(*direction, limit)
        );

        const auto intersects = [&](
            math::Vector3 origin,
            math::Vector3 dir
        )
        {
            return geometry::pickFace(
                mesh,
                inv,
                {origin, dir, limit},
                &object.localBounds(), {}, object.faceTree()
            ).has_value();
        };

        return intersects(axis.base, *direction) ||
               intersects(last, math::scale(*direction, -1.0))
            ? Approach::Blocked
            : Approach::Clear;
    }

    // =========================================================
    // SUPPORT EVALUATION
    // =========================================================

    SupportResult Support::evaluate(
        const ObjectState& object,
        const SceneState& scene) const
    {
        const auto placement = evaluateSupportBase(
            m_anchor,
            object,
            m_base,
            m_profile.footRadius,
            scene
        );

        if (!placement.ready())
        {
            return {
                placement,
                BodyStatus::NotBuilt
            };
        }

        const auto& axis = *placement.axis;

        // =====================================================
        // CACHE VALIDATION
        // =====================================================

        const auto same = [](
            math::Vector3 a,
            math::Vector3 b)
        {
            return a.x == b.x &&
                   a.y == b.y &&
                   a.z == b.z;
        };

        // A rotation can change the tip normal at a fixed contact.
        const auto& pose = object.transform().modelMatrix();
        if (m_cache &&
            (!m_profile.spatial || m_cache->pose.elements() == pose.elements()) &&
            same(m_cache->axis.base, axis.base) &&
            same(m_cache->axis.contact, axis.contact))
        {
            // A print volume change may invalidate an
            // intermediate ring without changing the axis.
            if (!scene.printVolume()->check(
                    m_cache->bounds
                ).inside())
            {
                return {
                    placement,
                    BodyStatus::OutsideVolume
                };
            }

            return {
                placement,
                BodyStatus::Ready,
                m_cache->mesh,
                m_cache->bounds
            };
        }

        // =====================================================
        // GEOMETRY RECONSTRUCTION
        // =====================================================

        try
        {
            auto mesh =
                std::make_shared<const geometry::Mesh>(
                    makeProfiledSupport(
                        m_anchor,
                        object,
                        m_base,
                        m_profile,
                        scene
                    )
                );

            const auto bounds =
                geometry::boundingBox(*mesh).value();

            // Commit only after successful generation
            // and bounding box calculation.
            m_cache = Cache{
                axis,
                pose,
                bounds,
                mesh
            };

            return {
                placement,
                BodyStatus::Ready,
                mesh,
                bounds
            };
        }
        catch (const std::invalid_argument&)
        {
            return {
                placement,
                BodyStatus::InvalidProfile
            };
        }
        catch (const std::out_of_range&)
        {
            return {
                placement,
                BodyStatus::OutsideVolume
            };
        }
        catch (const std::domain_error&)
        {
            return {
                placement,
                BodyStatus::Degenerate
            };
        }
        catch (const std::overflow_error&)
        {
            return {
                placement,
                BodyStatus::NumericOverflow
            };
        }
        catch (const std::length_error&)
        {
            return {
                placement,
                BodyStatus::CapacityExceeded
            };
        }
    }

    // =========================================================
    // SUPPORT SELECTION
    // =========================================================

    bool SupportCollection::select(
        std::optional<SupportId> id)
    {
        if (id && !m_items.contains(*id))
        {
            return false;
        }

        m_selected = id;

        return true;
    }

    // =========================================================
    // SUPPORT INSERTION
    // =========================================================

    std::optional<SupportId> SupportCollection::insert(
        Support draft,
        const ObjectState& object,
        const SceneState& scene)
    {
        if (check(draft, object, scene) != Path::Clear)
        {
            return std::nullopt;
        }

        if (m_lastId ==
            (std::numeric_limits<SupportId>::max)())
        {
            throw std::overflow_error(
                "Support IDs exhausted."
            );
        }

        // Publish the ID only after successful allocation.
        const auto id = m_lastId + 1;

        m_items.emplace(
            id,
            std::move(draft)
        );

        m_status.clear();

        m_lastId = id;

        return id;
    }

    // =========================================================
    // TRANSACTIONAL SUPPORT EDITING
    // =========================================================

    bool SupportCollection::edit(
        SupportId id,
        SupportBase base,
        SupportProfile profile,
        const ObjectState& object,
        const SceneState& scene)
    {
        const auto it = m_items.find(id);

        if (it == m_items.end())
        {
            return false;
        }

        // Preserve the original surface attachment.
        Support draft(
            it->second.anchor(),
            base,
            profile
        );

        if (check(draft, object, scene, id) != Path::Clear)
        {
            return false;
        }

        // The original definition remains intact until
        // the candidate has passed every validation.
        static_assert(
            std::is_nothrow_move_assignable_v<Support>
        );

        it->second = std::move(draft);

        m_status.clear();

        return true;
    }

    // =========================================================
    // SUPPORT REMOVAL
    // =========================================================

    bool SupportCollection::erase(SupportId id)
    {
        if (m_items.erase(id) == 0)
        {
            return false;
        }

        m_status.clear();

        if (m_selected == id)
        {
            m_selected.reset();
        }

        return true;
    }

    // =========================================================
    // SUCCESSFUL MODEL REPLACEMENT
    // =========================================================

    void SupportCollection::modelReplaced() noexcept
    {
        m_status.clear();

        m_owner.reset();

        m_selected.reset();

        for (auto& entry : m_items)
        {
            entry.second.releaseMesh();
        }
    }
}