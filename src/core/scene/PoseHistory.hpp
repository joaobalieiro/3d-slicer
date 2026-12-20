#pragma once

#include "Transform.hpp"

#include <array>
#include <cmath>
#include <cstddef>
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
     * All history management operations use constant time
     * and fixed storage, excluding external callbacks.
     */
    class PoseHistory final
    {
    public:
        using Pose = Transform::Pose;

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
            m_first = 0;
            m_cursor = 0;
            m_last = 0;

            m_states[0] = initial;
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
            if (samePose(at(m_cursor), pose))
            {
                return;
            }

            // Advance the circular storage origin when
            // all available history slots are occupied.
            if (m_cursor == CAPACITY - 1)
            {
                m_first = (m_first + 1) % CAPACITY;
            }
            else
            {
                ++m_cursor;
            }

            // Discard the previous redo branch.
            m_last = m_cursor;

            at(m_cursor) = pose;
        }

        /**
         * @brief Restores a previous or subsequent pose.
         *
         * @param direction Requested history direction.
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
            Apply apply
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

            apply(target);

            // Commit cursor movement only after success.
            m_cursor = next;

            return true;
        }

    private:
        // =====================================================
        // CIRCULAR STORAGE
        // =====================================================

        // 100 reversible operations plus one baseline state.
        static constexpr std::size_t CAPACITY = 101;

        std::array<Pose, CAPACITY> m_states{};

        // Physical index of the oldest reachable pose.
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