#include "SupportCollection.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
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

        // makeRingMesh stores two cap centers, then six
        // vertices per angle. Each column has two cap
        // triangles and ten side triangles.
        bool intersects(
            const SupportResult& body,
            const geometry::Mesh& mesh,
            const math::Matrix4* model = nullptr,
            const Contact* allowed = nullptr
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

            // Each pair of consecutive horizontal rings
            // defines one convex section.
            std::array<std::vector<Plane>, 5> bands;

            for (std::size_t j = 0; j < bands.size(); ++j)
            {
                auto& planes = bands[j];

                // Horizontal lower and upper boundaries.
                planes.push_back({
                    v[2 + j],
                    {0, 0, -1}
                });

                planes.push_back({
                    v[3 + j],
                    {0, 0, 1}
                });

                // One outward plane for each lateral side.
                for (
                    std::size_t i = 0;
                    i < solid.faceCount() / 12;
                    ++i
                )
                {
                    const auto f = 12 * i + 2 + 2 * j;

                    planes.push_back({
                        v[2 + 6 * i + j],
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

            for (const auto& face : mesh.faces())
            {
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
                    continue;
                }

                for (
                    std::size_t j = 0;
                    j < bands.size();
                    ++j
                )
                {
                    // Reject sections outside the triangle's
                    // vertical interval.
                    if (bounds.maximum.z < v[2 + j].z ||
                        bounds.minimum.z > v[3 + j].z)
                    {
                        continue;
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
                    if (!allowed || j != 4)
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
            }

            return false;
        }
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
            const auto n = geometry::faceUnitNormal(
                object.mesh(),
                m_anchor.faceIndex()
            ).value();

            const auto& t = object.transform();

            // Normals transform by the inverse transpose,
            // including under non-uniform scaling.
            const auto w = math::transform(
                math::transpose(t.inverseMatrix()),
                {n.x, n.y, n.z, 0}
            );

            const auto normal = math::normalize({
                w.x,
                w.y,
                w.z
            });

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
                object.mesh(),
                &t.modelMatrix(),
                &tip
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
                if (intersects(body, *peer.mesh))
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
        const SupportAxis& axis
    ) const
    {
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
                &object.localBounds()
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

        // A profile edit creates a fresh definition.
        // Within this definition, exact endpoint equality
        // is enough to reuse the world-space mesh.
        if (m_cache &&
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