#pragma once

#include "io/ImportedModel.hpp"
#include "render/RenderMesh.hpp"
#include "scene/ObjectState.hpp"

#include <filesystem>
#include <future>
#include <memory>
#include <stop_token>

namespace slicer::app
{
    /**
     * @brief CPU-only candidate for a transactional scene replacement.
     *
     * The object borrows the immutable mesh at a stable heap address.
     * Declaration order ensures the object is destroyed before its owner.
     * Upload data is temporary and can be released after the GPU transfer.
     */
    struct PreparedModel
    {
        std::unique_ptr<const io::ImportedModel> model;
        std::unique_ptr<scene::ObjectState> object;
        render::IndexedRenderMesh upload;
    };

    /**
     * @brief Prepares indexed positions, face indices and flat normals for upload.
     * @throws std::runtime_error if no triangle can be rendered.
     * @throws std::length_error if the indexed mesh exceeds storage limits.
     */
    [[nodiscard]] render::IndexedRenderMesh prepareUpload(const geometry::Mesh& mesh);

    /**
     * @brief Manages one background import, including unconsumed results.
     *
     * Call the public methods from one controlling thread. The worker
     * captures its path and stop token by value. It never touches UI
     * objects, graphics resources or the active model.
     *
     * Cancellation is cooperative between CPU stages. Destruction of an
     * outstanding async future may wait for the current stage to return.
     */
    class ModelImport final
    {
    public:
        ModelImport() = default;
        ModelImport(const ModelImport&) = delete;
        ModelImport& operator=(const ModelImport&) = delete;
        ~ModelImport();

        /**
         * @brief Starts work without blocking on file access.
         * @return False if a previous request has not been collected.
         * @throws std::system_error if the worker cannot be launched.
         */
        [[nodiscard]] bool start(std::filesystem::path path);

        /** @brief Discards the current result, even if it is already ready. */
        void cancel() noexcept;

        /** @brief True from successful launch through result collection. */
        [[nodiscard]] bool busy() const noexcept;

        /** @brief Checks completion without waiting for the worker. */
        [[nodiscard]] bool ready() const;

        /**
         * @brief Collects a completed result or propagates its exception.
         * @return Null when canceled. The importer is reusable after collection.
         * @throws std::logic_error if there is no completed request.
         */
        [[nodiscard]] std::unique_ptr<PreparedModel> take();

    private:
        std::stop_source m_stop{std::nostopstate};
        std::future<std::unique_ptr<PreparedModel>> m_future;
    };
}
