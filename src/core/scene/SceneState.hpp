#pragma once

#include <optional>

#include "PrintVolume.hpp"

namespace slicer::scene
{
    /**
     * @brief Owns the applied session limits independently of any model.
     *
     * A new session has no configured volume. Draft text belongs to the UI.
     * All operations take constant time and auxiliary space.
     */
    class SceneState final
    {
    public:
        /**
         * @brief Applies all three dimensions as one change.
         * @param dimensions Full X and Y spans and positive Z height in mm.
         * @throws std::invalid_argument If PrintVolume rejects the dimensions.
         *         The previous configuration remains unchanged.
         */
        void applyPrintVolume(math::Vector3 dimensions)
        {
            // Construct before assignment. In-place replacement could
            // discard the active value before validation succeeds.
            m_volume = PrintVolume(dimensions);
        }

        /** @brief Removes the session limits. Repeated calls are safe. */
        void clearPrintVolume() noexcept
        {
            m_volume.reset();
        }

        /**
         * @return Read-only access to the optional volume owned by this session.
         *         Do not retain references to its value across changes.
         */
        [[nodiscard]] const std::optional<PrintVolume>& printVolume() const noexcept
        {
            return m_volume;
        }

        /**
         * @return Current plate bounds in world millimeters, or std::nullopt
         *         when the session has no configured volume.
         */
        [[nodiscard]] std::optional<geometry::AABB> plateBounds() const noexcept
        {
            if (!m_volume)
            {
                return std::nullopt;
            }

            return buildPlateBounds(*m_volume);
        }

    private:
        std::optional<PrintVolume> m_volume;
    };
}