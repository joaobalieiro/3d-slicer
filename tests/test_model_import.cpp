#include "ImportTestSupport.hpp"
#include "app/ModelImport.hpp"

#include <chrono>
#include <exception>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>

namespace
{
    using slicer::app::ModelImport;

    // A bounded test wait replaces the GUI timer in this executable.
    void waitForResult(const ModelImport& job)
    {
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!job.ready())
        {
            if (!job.busy() || std::chrono::steady_clock::now() >= deadline)
            {
                throw std::runtime_error("Import did not complete.");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
}

// Accept native paths, including non-ASCII filenames on Windows.
#if defined(_MSC_VER)
int wmain(int argc, wchar_t* argv[])
#else
int main(int argc, char* argv[])
#endif
{
    using namespace slicer::tests;

    // CTest runs without arguments. Timings never decide a test result.
    if (argc > 1)
    {
        try
        {
            if (argc != 3 || std::filesystem::path(argv[1]) != "--benchmark")
            {
                std::cerr << "Usage: model_import_tests --benchmark FILE\n";
                return 2;
            }

            using Clock = std::chrono::steady_clock;
            using Ms = std::chrono::duration<double, std::milli>;
            const std::filesystem::path path(argv[2]);
            const auto t0 = Clock::now();
            const auto model = slicer::io::loadImportedModel(path);
            const auto t1 = Clock::now();
            const auto& mesh = model.imported.mesh;
            const slicer::scene::ObjectState object(mesh, model.bounds);
            const auto t2 = Clock::now();
            const auto upload = slicer::app::prepareUpload(mesh);
            const auto t3 = Clock::now();

            std::cout << "vertices=" << mesh.vertexCount()
                      << " triangles=" << mesh.faceCount()
                      << " draw_vertices=" << upload.vertexCount()
                      << " positions=" << upload.positions.size()
                      << " skipped=" << upload.skippedFaceCount
                      << " gpu_bytes=" << upload.byteCount()
                      << " bvh=" << (object.faceTree() != nullptr)
                      << " load_ms=" << Ms(t1 - t0).count()
                      << " scene_ms=" << Ms(t2 - t1).count()
                      << " buffer_ms=" << Ms(t3 - t2).count()
                      << " total_ms=" << Ms(t3 - t0).count() << '\n';
            return 0;
        }
        catch (const std::exception& error)
        {
            std::cerr << error.what() << '\n';
            return 1;
        }
    }

    TemporaryDirectory folder("slicer-import-task");
    const auto obj = folder.path() / std::filesystem::path(u8"pe\u00e7a 1.obj");
    const auto stl = folder.path() / "triangle.stl";
    const auto bad = folder.path() / "invalid.obj";
    const auto flat = folder.path() / "degenerate.obj";
    writeText(obj, "v 0 0 0\nv 2 0 0\nv 0 1 0\nv 600 0 0\nf 1 2 3\n");
    writeText(stl,
        "solid test\nfacet normal 0 0 1\nouter loop\n"
        "vertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\n"
        "endloop\nendfacet\nendsolid test\n");
    writeText(bad, "v 0 0 0\nf 1 2 3\n");
    writeText(flat, "v 0 0 0\nv 1 0 0\nv 2 0 0\nf 1 2 3\n");

    TestRunner tests;
    tests.run("Idle import cannot be consumed", []()
    {
        ModelImport job;
        job.cancel();
        try
        {
            (void)job.take();
        }
        catch (const std::logic_error&)
        {
            return !job.busy() && !job.ready();
        }
        return false;
    });

    tests.run("Single flight includes completed but uncollected work", [&]()
    {
        ModelImport job;
        if (!job.start(obj) || job.start(stl))
        {
            return false;
        }
        waitForResult(job);
        if (job.start(stl))
        {
            return false;
        }
        auto result = job.take();
        return result && !job.busy() && !job.ready() &&
            result->model->sourcePath == obj &&
            result->upload.vertexCount() == 3 &&
            result->upload.positions.size() == 3 &&
            result->upload.triangles.size() == 1 &&
            result->upload.normals.size() == 1 &&
            result->upload.byteCount() == 60 &&
            result->object->worldBounds().maximum.x == 600 &&
            result->object->surfaceBounds().value().maximum.x == 2;
    });

    tests.run("Owner transfer preserves transform and face membership", [&]()
    {
        ModelImport job;
        if (!job.start(obj))
        {
            return false;
        }
        waitForResult(job);
        auto pending = job.take();
        if (!pending)
        {
            return false;
        }
        auto owner = std::move(pending->model);
        auto object = std::move(pending->object);
        pending.reset();
        auto pose = object->transform().pose();
        pose.scale.x = 2.0;
        object->setPose(pose);
        return owner->imported.mesh.vertexCount() == 4 &&
            object->surfaceBounds().value().dimensions().x == 4.0;
    });

    tests.run("Cancel before collection and reuse for STL", [&]()
    {
        ModelImport job;
        if (!job.start(obj))
        {
            return false;
        }
        job.cancel();
        job.cancel();
        waitForResult(job);
        if (job.take() || !job.start(stl))
        {
            return false;
        }
        waitForResult(job);
        auto result = job.take();
        return result && result->upload.vertexCount() == 3 &&
            result->model->sourcePath == stl;
    });

    tests.run("Cancellation wins over a ready result", [&]()
    {
        ModelImport job;
        if (!job.start(obj))
        {
            return false;
        }
        waitForResult(job);
        job.cancel();
        return !job.take() && !job.busy();
    });

    tests.run("Errors release the worker and preserve the previous candidate", [&]()
    {
        ModelImport job;
        if (!job.start(stl))
        {
            return false;
        }
        waitForResult(job);
        const auto previous = job.take();
        for (const auto& path : {bad, flat, folder.path() / "missing.obj"})
        {
            if (!job.start(path))
            {
                return false;
            }
            waitForResult(job);
            try
            {
                (void)job.take();
                return false;
            }
            catch (const std::exception&)
            {
                if (job.busy() || !previous || previous->model->sourcePath != stl)
                {
                    return false;
                }
            }
        }
        return true;
    });

    tests.run("Shutdown with outstanding work", [&]()
    {
        ModelImport job;
        return job.start(obj);
    });
    return tests.finish();
}
