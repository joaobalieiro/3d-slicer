#pragma once

#include "Transform.hpp"
#include "SupportCollection.hpp"

#include <utility>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace slicer::scene
{
    /**
     * @brief Bounded history of validated transformations
     *        belonging to a single scene object.
     *
     * Stores 100 reversible operations and the oldest
     * reachable transformation state.
     *
     * Uses circular storage to avoid shifting elements
     * when the maximum history capacity is reached.
     *
     * No mesh buffers, object pointers or graphical
     * resources are retained.
     *
     * Each support edit keeps only its old and new definitions.
     * Pose entries use constant space. Joint storage is linear
     * in the number of joints in the edited definitions.
     */
    class PoseHistory final
    {
    public:
        using Pose = Transform::Pose;

        /// Changes only on a reset, a committed edit, undo or redo.
        [[nodiscard]] std::uint64_t revision() const noexcept { return m_revision; }

        /**
         * @brief Supported history navigation directions.
         */
        enum class Direction
        {
            Undo,
            Redo
        };

        /**
         * @brief Initializes a new transformation timeline.
         *
         * @param initial Initial validated object pose.
         *
         * Discards all previously reachable undo and redo
         * states without reallocating storage.
         */
        void reset(const Pose& initial) noexcept
        {
            ++m_revision;
            m_first = 0;
            m_cursor = 0;
            m_last = 0;

            m_states[0] = initial;

            m_changes.fill(nullptr);
        }

        /**
         * @brief Returns the last committed transformation.
         *
         * @return Independent copy of the current history pose.
         *
         * Intermediate graphical drag previews are excluded
         * until their corresponding interaction is completed.
         *
         * Reading the current state does not move the history
         * cursor or invalidate available redo operations.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        [[nodiscard]]
        Pose current() const noexcept
        {
            return m_states[
                (m_first + m_cursor) % CAPACITY
            ];
        }

        /**
         * @brief Records a successfully validated pose.
         *
         * @param pose Current committed transformation.
         *
         * Identical transformations preserve the existing
         * history, including available redo operations.
         *
         * A new transformation following an undo discards
         * the obsolete redo branch.
         *
         * When storage is full, the oldest reachable state
         * is replaced in constant time.
         */
        void record(const Pose& pose)
        {
            push(pose, {});
        }

        /**
         * @brief Inserts, replaces or deletes a support.
         *
         * @param group Active support collection.
         * @param draft Proposed definition, or std::nullopt
         *        to delete the selected support.
         * @param object Current support owner.
         * @param scene Current print limits.
         *
         * @return False on rejection, preserving history
         *         and committed definitions.
         *
         * @throws std::bad_alloc On allocation failure.
         *
         * Uses the collection collision checks and copies
         * one pair of support definitions.
         */
        bool change(
            SupportCollection& group,
            std::optional<Support> draft,
            const ObjectState& object,
            const SceneState& scene
        )
        {
            auto id = group.selected();

            if (!id && !draft)
            {
                return false;
            }

            auto op = std::make_shared<Change>();

            // Preserve the original definition without
            // retaining generated geometry.
            if (id)
            {
                op->before = group.items().at(*id);

                op->before->releaseMesh();
            }

            if (draft)
            {
                op->after = *draft;

                op->after->releaseMesh();

                if (id)
                {
                    // Replacement may also change the
                    // surface anchor during tip dragging.
                    if (group.check(
                            *draft,
                            object,
                            scene,
                            id
                        ) != Support::Approach::Clear)
                    {
                        return false;
                    }

                    group.m_items.at(*id) =
                        std::move(*draft);

                    group.m_status.clear();
                }
                else
                {
                    id = group.insert(
                        std::move(*draft),
                        object,
                        scene
                    );

                    if (!id)
                    {
                        return false;
                    }

                    group.select(id);
                }
            }
            else
            {
                group.erase(*id);
            }

            op->id = *id;

            push(current(), std::move(op));

            return true;
        }

    private:
        struct Change
        {
            SupportId id{};

            std::optional<Support> before;
            std::optional<Support> after;
        };

        /**
         * @brief Appends a pose or support operation
         *        to the shared circular timeline.
         */
        void push(
            const Pose& pose,
            std::shared_ptr<const Change> op
        )
        {
            if (!op && samePose(at(m_cursor), pose))
            {
                return;
            }

            // A new branch makes all later commands unreachable. Release
            // their joint vectors now, including entries across the wrap.
            for (auto i = m_cursor + 1; i <= m_last; ++i)
            {
                m_changes[(m_first + i) % CAPACITY].reset();
            }

            // Advance the circular storage origin when
            // all available history slots are occupied.
            if (m_cursor == CAPACITY - 1)
            {
                m_first = (m_first + 1) % CAPACITY;
                // The new baseline has no incoming reversible edge.
                m_changes[m_first].reset();
            }
            else
            {
                ++m_cursor;
            }

            // Discard the previous redo branch.
            m_last = m_cursor;

            at(m_cursor) = pose;

            m_changes[
                (m_first + m_cursor) % CAPACITY
            ] = std::move(op);
            ++m_revision;
        }

    public:
        /**
         * @brief Restores a previous or subsequent pose.
         *
         * @param direction Requested history direction.
         * @param group Collection receiving support transitions, if any.
         * @param apply Callback responsible for validating
         *        and committing the candidate transformation.
         *
         * @return True when a transformation was restored.
         *         False when the requested state is unavailable.
         *
         * The callback must either commit the complete pose
         * or throw without changing the active object.
         *
         * The history cursor advances only after successful
         * completion of the callback.
         *
         * Callback exceptions propagate to the caller.
         */
        template<class Apply>
        bool restore(
            Direction direction,
            Apply apply,
            SupportCollection* group = nullptr
        )
        {
            const bool undo =
                direction == Direction::Undo;

            if (
                (undo && m_cursor == 0) ||
                (!undo && m_cursor == m_last)
            )
            {
                return false;
            }

            const auto next = undo
                ? m_cursor - 1
                : m_cursor + 1;

            // Copy the candidate before invoking external
            // transformation validation.
            const Pose target = at(next);

            // A support command belongs to the transition
            // ending at its newly committed state.
            const auto& op = m_changes[
                (m_first + (undo ? m_cursor : next)) %
                CAPACITY
            ];

            if (op)
            {
                if (!group)
                {
                    return false;
                }

                auto value = undo
                    ? op->before
                    : op->after;

                if (value)
                {
                    group->m_items.insert_or_assign(
                        op->id,
                        std::move(*value)
                    );

                    group->select(op->id);
                }
                else
                {
                    group->erase(op->id);

                    group->select(std::nullopt);
                }

                // Reevaluate restored definitions under
                // the current print limits and pose.
                group->m_status.clear();
            }
            else
            {
                apply(target);
            }

            // Commit cursor movement only after success.
            m_cursor = next;
            ++m_revision;

            return true;
        }

    private:
        // =====================================================
        // CIRCULAR STORAGE
        // =====================================================

        // 100 reversible operations plus one baseline state.
        static constexpr std::size_t CAPACITY = 101;

        std::array<Pose, CAPACITY> m_states{};

        std::array<
            std::shared_ptr<const Change>,
            CAPACITY
        > m_changes{};

        // Physical index of the oldest reachable pose.
        std::uint64_t m_revision = 0;
        std::size_t m_first = 0;

        // Logical index of the current committed pose.
        std::size_t m_cursor = 0;

        // Logical index of the newest reachable pose.
        std::size_t m_last = 0;

        /**
         * @brief Converts a logical history index into
         *        its corresponding circular storage slot.
         *
         * @param index Valid logical history index.
         */
        Pose& at(std::size_t index) noexcept
        {
            return m_states[
                (m_first + index) % CAPACITY
            ];
        }

        // =====================================================
        // TRANSFORMATION COMPARISON
        // =====================================================

        /**
         * @brief Checks whether two poses represent the
         *        same stored transformation.
         *
         * Translation and scale remain exact. Compare dimensionless
         * matrix entries within a few rounding units so that retyping
         * an Euler angle cannot erase redo through conversion noise.
         * Opposite signs of a unit quaternion encode the same rotation.
         */
        static bool samePose(
            const Pose& a,
            const Pose& b
        )
        {
            const auto equal =
                [](const auto& u, const auto& v)
            {
                return
                    u.x == v.x &&
                    u.y == v.y &&
                    u.z == v.z;
            };

            if (!equal(a.translation, b.translation) ||
                !equal(a.scale, b.scale))
            {
                return false;
            }

            constexpr double tolerance =
                16.0 * std::numeric_limits<double>::epsilon();

            const auto left = a.rotation.toMatrix();
            const auto right = b.rotation.toMatrix();

            for (std::size_t row = 0; row < 3; ++row)
            {
                for (std::size_t col = 0; col < 3; ++col)
                {
                    if (std::abs(left(row, col) - right(row, col)) >
                        tolerance)
                    {
                        return false;
                    }
                }
            }

            return true;
        }
    };
}