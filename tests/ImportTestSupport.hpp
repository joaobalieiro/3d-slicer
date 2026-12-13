#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "geometry/Mesh.hpp"

namespace slicer::tests
{
    namespace fs = std::filesystem;

    using Bytes = std::vector<std::uint8_t>;

    inline constexpr double TEST_EPSILON = 1e-9;

    // =========================================================
    // TEMPORARY DIRECTORY MANAGEMENT
    // =========================================================

    class TemporaryDirectory
    {
    public:
        explicit TemporaryDirectory(
            std::string_view prefix
        )
        {
            const auto base =
                fs::temp_directory_path();

            const auto timestamp =
                std::chrono::steady_clock::now()
                    .time_since_epoch()
                    .count();

            for (int attempt = 0; attempt < 100; ++attempt)
            {
                const auto candidate =
                    base /
                    (
                        std::string(prefix) +
                        "-" +
                        std::to_string(timestamp) +
                        "-" +
                        std::to_string(attempt)
                    );

                std::error_code error;

                // Acquire exclusive ownership through
                // directory creation, not an existence check.
                if (fs::create_directory(candidate, error))
                {
                    m_path = candidate;

                    return;
                }

                if (error)
                {
                    throw fs::filesystem_error(
                        "Unable to create test directory",
                        candidate,
                        error
                    );
                }
            }

            throw std::runtime_error(
                "Unable to obtain a unique test directory."
            );
        }

        TemporaryDirectory(
            const TemporaryDirectory&
        ) = delete;

        TemporaryDirectory& operator=(
            const TemporaryDirectory&
        ) = delete;

        ~TemporaryDirectory() noexcept
        {
            std::error_code error;

            fs::remove_all(m_path, error);

            if (error)
            {
                std::cerr
                    << "Warning: unable to remove "
                    << "temporary test directory: "
                    << m_path << '\n';
            }
        }

        const fs::path& path() const noexcept
        {
            return m_path;
        }

    private:
        fs::path m_path;
    };

    // =========================================================
    // FIXTURE WRITING
    // =========================================================

    inline void writeText(
        const fs::path& path,
        std::string_view content
    )
    {
        std::ofstream file(
            path,
            std::ios::binary | std::ios::trunc
        );

        if (!file)
        {
            throw std::runtime_error(
                "Unable to create text test fixture."
            );
        }

        if (!content.empty())
        {
            file.write(
                content.data(),
                static_cast<std::streamsize>(
                    content.size()
                )
            );
        }

        file.close();

        if (!file)
        {
            throw std::runtime_error(
                "Unable to write text test fixture."
            );
        }
    }

    inline void writeBinary(
        const fs::path& path,
        const Bytes& bytes
    )
    {
        std::ofstream file(
            path,
            std::ios::binary | std::ios::trunc
        );

        if (!file)
        {
            throw std::runtime_error(
                "Unable to create binary test fixture."
            );
        }

        if (!bytes.empty())
        {
            file.write(
                reinterpret_cast<const char*>(
                    bytes.data()
                ),
                static_cast<std::streamsize>(
                    bytes.size()
                )
            );
        }

        file.close();

        if (!file)
        {
            throw std::runtime_error(
                "Unable to write binary test fixture."
            );
        }
    }

    // =========================================================
    // NUMERICAL AND STRUCTURAL COMPARISONS
    // =========================================================

    inline bool matchesScalar(
        double actual,
        double expected,
        double tolerance = TEST_EPSILON
    )
    {
        return
            std::isfinite(actual) &&
            std::abs(actual - expected) <= tolerance;
    }

    inline bool matchesVector(
        const math::Vector3& actual,
        const math::Vector3& expected
    )
    {
        return
            matchesScalar(actual.x, expected.x) &&
            matchesScalar(actual.y, expected.y) &&
            matchesScalar(actual.z, expected.z);
    }

    inline bool matchesFace(
        const geometry::Mesh& mesh,
        std::size_t faceIndex,
        const std::array<geometry::VertexIndex, 3>& expected
    )
    {
        return
            faceIndex < mesh.faceCount() &&
            mesh.faces()[faceIndex].indices == expected;
    }

    // =========================================================
    // EXCEPTION VALIDATION
    // =========================================================

    template<typename Operation>
    bool rejects(
        Operation&& operation,
        std::string_view expectedMessage
    )
    {
        try
        {
            (void)operation();
        }
        catch (const std::runtime_error& error)
        {
            const std::string_view message(error.what());

            if (
                message.find(expectedMessage) !=
                std::string_view::npos
            )
            {
                return true;
            }

            std::cerr
                << "Unexpected error message: "
                << error.what() << '\n';

            return false;
        }

        return false;
    }

    // =========================================================
    // TEST EXECUTION
    // =========================================================

    class TestRunner
    {
    public:
        template<typename Operation>
        void run(
            std::string_view name,
            Operation&& operation
        )
        {
            ++m_total;

            bool passed = false;

            try
            {
                passed = operation();
            }
            catch (const std::exception& error)
            {
                std::cerr
                    << "Unexpected exception: "
                    << error.what() << '\n';
            }
            catch (...)
            {
                std::cerr
                    << "Unexpected unknown exception.\n";
            }

            if (!passed)
            {
                ++m_failures;
            }

            auto& output =
                passed ? std::cout : std::cerr;

            output
                << (passed ? "[PASS] " : "[FAIL] ")
                << name << '\n';
        }

        int finish() const
        {
            std::cout
                << "\nTotal tests: "
                << m_total << '\n';

            std::cout
                << "Passed: "
                << m_total - m_failures << '\n';

            std::cout
                << "Failed: "
                << m_failures << '\n';

            return m_failures == 0
                ? EXIT_SUCCESS
                : EXIT_FAILURE;
        }

    private:
        std::size_t m_total = 0;
        std::size_t m_failures = 0;
    };
}