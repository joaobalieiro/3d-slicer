#include "SupportCollection.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace slicer::scene
{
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
        if (!draft.evaluate(object, scene).ready())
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

        if (!draft.evaluate(object, scene).ready())
        {
            return false;
        }

        // The original definition remains intact until
        // the candidate has passed every validation.
        static_assert(
            std::is_nothrow_move_assignable_v<Support>
        );

        it->second = std::move(draft);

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
        m_selected.reset();

        for (auto& entry : m_items)
        {
            entry.second.releaseMesh();
        }
    }
}