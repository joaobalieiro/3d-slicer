#include "ModelImport.hpp"

#include <chrono>
#include <limits>
#include <stdexcept>
#include <utility>

namespace slicer::app
{
    namespace
    {
        std::unique_ptr<PreparedModel> prepare(
            const std::filesystem::path& path,
            std::stop_token stop
        )
        {
            if (stop.stop_requested())
            {
                return nullptr;
            }

            auto candidate = std::make_unique<PreparedModel>();
            candidate->model = std::make_unique<const io::ImportedModel>(
                io::loadImportedModel(path)
            );

            if (stop.stop_requested())
            {
                return nullptr;
            }

            const auto& model = *candidate->model;
            candidate->object = std::make_unique<scene::ObjectState>(
                model.imported.mesh,
                model.bounds
            );

            if (stop.stop_requested())
            {
                return nullptr;
            }

            candidate->upload = prepareUpload(model.imported.mesh);
            if (stop.stop_requested())
            {
                return nullptr;
            }

            return candidate;
        }
    }

    render::RenderMesh prepareUpload(const geometry::Mesh& mesh)
    {
        constexpr auto limit = static_cast<std::size_t>(
            (std::numeric_limits<int>::max)()
        );
        auto data = render::buildRenderMesh(mesh, limit, limit);
        if (data.vertexCount() == 0)
        {
            throw std::runtime_error("Mesh has no renderable triangles.");
        }
        return data;
    }

    ModelImport::~ModelImport()
    {
        cancel();
    }

    bool ModelImport::start(std::filesystem::path path)
    {
        if (busy())
        {
            return false;
        }

        m_stop = std::stop_source{};
        m_future = std::async(
            std::launch::async, prepare, std::move(path), m_stop.get_token()
        );
        return true;
    }

    void ModelImport::cancel() noexcept
    {
        if (busy())
        {
            m_stop.request_stop();
        }
    }

    bool ModelImport::busy() const noexcept
    {
        return m_future.valid();
    }

    bool ModelImport::ready() const
    {
        return busy() &&
            m_future.wait_for(std::chrono::seconds{0}) == std::future_status::ready;
    }

    std::unique_ptr<PreparedModel> ModelImport::take()
    {
        if (!ready())
        {
            throw std::logic_error("No completed model import.");
        }

        // A cancellation on the controlling thread takes precedence over
        // an unconsumed success or failure. Always release the future.
        if (m_stop.stop_requested())
        {
            m_future = {};
            return nullptr;
        }

        return m_future.get();
    }
}
