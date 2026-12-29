#include "ModelInformationPanel.hpp"

#include "io/ImportedModel.hpp"
#include "Viewport.hpp"
#include "slicing/SliceLayer.hpp"

#include <QGroupBox>
#include <QLineEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QThreadPool>
#include <QTimer>
#include <QVBoxLayout>

#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <stop_token>
#include <stdexcept>

#include <QFormLayout>
#include <QLabel>
#include <QWidget>

namespace
{
    /**
     * @brief Creates a read-only information value label.
     *
     * @param parent Widget responsible for label ownership.
     * @return Newly created value label.
     */
    QLabel* createValueLabel(QWidget* parent)
    {
        auto* label =
            new QLabel(QStringLiteral("-"), parent);

        // Imported filenames must be displayed as
        // literal text rather than interpreted as HTML.
        label->setTextFormat(Qt::PlainText);

        // Allow users to copy filenames and numerical values.
        label->setTextInteractionFlags(
            Qt::TextSelectableByMouse
        );

        // Permit long filenames to occupy multiple lines
        // instead of unnecessarily expanding the panel.
        label->setWordWrap(true);

        return label;
    }

    /**
     * @brief Formats a geometric length in millimeters.
     *
     * @param value Length expressed in millimeters.
     * @return Formatted numerical value with its unit.
     */
    QString formatLength(double value)
    {
        // General notation preserves small nonzero
        // dimensions without forcing fixed decimal places.
        // Scientific notation may be used for extreme values.
        return QStringLiteral("%1 mm").arg(
            QString::number(value, 'g', 10)
        );
    }
}

// =============================================================
// PANEL INITIALIZATION
// =============================================================

// Only the GUI thread reads the viewport. A worker owns an immutable
// model, a pose and a private copy of the committed support caches.
class StackPanel final : public QGroupBox
{
    using Capture = std::shared_ptr<const slicer::slicing::SliceScene>;
    using Metrics = slicer::slicing::StackMetrics;
    using Inspection = slicer::slicing::StackInspection;

    struct Progress
    {
        std::atomic<std::size_t> total{}, completed{};
    };
    struct Output
    {
        Capture scene;
        std::optional<Metrics> metrics;
        std::optional<Inspection> inspection;
        QString problem;
    };
    struct Input
    {
        std::uint64_t history;
        std::shared_ptr<const slicer::scene::ObjectState::Identity> model;
        double x, y, z, height;
        bool operator==(const Input&) const = default;
    };

    Viewport& view;
    QLineEdit* height;
    QPushButton* calculate;
    QPushButton* cancel;
    QProgressBar* progress;
    QLabel* result;
    QTimer timer;
    std::optional<Input> input;
    std::shared_ptr<Progress> counters;
    std::future<Output> job;
    std::stop_source stop;
    std::uint64_t generation{};
    std::optional<Output> current;

    std::optional<Input> readInput() const
    {
        if (!view.m_model || !view.m_object || !view.m_scene.printVolume()) return {};
        bool ok = false;
        const auto h=height->text().trimmed().replace(',', '.').toDouble(&ok);
        if (!ok || !std::isfinite(h) || !(h>0)) return {};
        const auto size=view.m_scene.printVolume()->dimensions();
        return Input{view.m_history.revision(),view.m_object->identity(),
                     size.x,size.y,size.z,h};
    }

    void invalidate()
    {
        if (!input || input==readInput()) return;
        stop.request_stop();
        input.reset();
        current.reset();
        progress->hide();
        cancel->setEnabled(false);
        result->setText("Out of date. Slice the updated scene.");
        if (!job.valid()) timer.stop();
    }

    static Output compute(const slicer::scene::ObjectState& object,
                          const slicer::scene::SupportCollection& supports,
                          const slicer::scene::SceneState& limits, double h,
                          std::uint64_t id, const std::shared_ptr<Progress>& counters,
                          std::stop_token token)
    {
        using namespace slicer::slicing;
        const StackControl control{token,&counters->completed};
        const SlicePart parts[]={{1,object,supports}};
        Output out;
        out.scene=captureSliceScene(parts,limits,h,id,control);
        const auto state=out.scene->state();
        if (state==SliceState::Invalid)
        {
            switch (out.scene->plan.status())
            {
                case PlanStatus::IndexOverflow:
                    out.problem="Layer count exceeds the index range. Increase the layer height.";
                    break;
                case PlanStatus::InsufficientPrecision:
                    out.problem="Insufficient precision to separate layers. Increase the layer height.";
                    break;
                case PlanStatus::InvalidHeight:
                    out.problem="Enter a finite, positive layer height in mm.";
                    break;
                default:
                    out.problem="No usable geometry above the build plate. Check the model and its position.";
                    break;
            }
            return out;
        }
        counters->total.store(out.scene->plan.size(),std::memory_order_relaxed);
        if (state==SliceState::InspectionOnly)
        {
            out.inspection=inspectStack(out.scene,control);
            return out;
        }
        auto measured=measureStack(out.scene,StackMode::MetricsOnly,control);
        if (auto* metrics=std::get_if<Metrics>(&measured))
            out.metrics=std::move(*metrics);
        else
        {
            const auto& failure=std::get<StackFailure>(measured);
            const QString why=failure.reason==StackFailure::Reason::NumericRange
                ? "Numeric range exceeded" : "Unresolved layer geometry";
            out.problem=why;
            if (failure.layer)
                out.problem+=QString(" at layer %1").arg(qulonglong(*failure.layer+1));
            out.problem+=". No final volume.";
        }
        return out;
    }

    void start()
    {
        if (job.valid()) return;
        current.reset();
        input=readInput();
        if (!input)
        {
            result->setText("Open a model, apply print limits and enter a positive layer height.");
            timer.stop();
            return;
        }
        if (view.m_drag && view.m_drag->active)
        {
            result->setText("Finish moving the model before slicing.");
            input.reset();
            timer.stop();
            return;
        }

        try
        {
            counters=std::make_shared<Progress>();
            stop=std::stop_source{};
            const auto id=++generation;
            auto task=std::make_shared<std::packaged_task<Output()>>(
                [model=view.m_model, object=*view.m_object, supports=view.m_supports,
                 limits=view.m_scene, h=input->height, id, state=counters,
                 token=stop.get_token()]
                {
                    (void)model;
                    return compute(object,supports,limits,h,id,state,token);
                });
            job=task->get_future();
            QThreadPool::globalInstance()->start([task]{ (*task)(); });
            calculate->setEnabled(false);
            cancel->setEnabled(true);
            cancel->show();
            progress->setRange(0,0);
            progress->show();
            result->setText("Preparing the scene...");
            timer.start(50);
        }
        catch (const std::exception& ex)
        {
            stop.request_stop();
            job={};
            input.reset();
            result->setText(QString::fromUtf8(ex.what()));
            timer.stop();
        }
    }

    void publish(Output out)
    {
        using namespace slicer::slicing;
        if (!out.problem.isEmpty())
        {
            result->setText(out.problem);
            return;
        }
        if (out.metrics)
        {
            const auto& data=*out.metrics;
            result->setText(QString("Complete. %1 layers at %2 mm.\n"
                                    "Estimated volume %3 mL\nAdded by supports %4 mL\n"
                                    "Occupied height %5 mm")
                .arg(qulonglong(data.layers.size())).arg(input->height,0,'g',8)
                .arg(data.totalMl(),0,'g',7).arg(data.addedMl(),0,'g',7)
                .arg(data.sampledHeightMm,0,'g',7));
        }
        else
        {
            const auto& stats=out.inspection.value();
            QString message=QString("Inspection only. %1 layers checked. "
                                    "%2 unresolved sections. No final volume.")
                .arg(qulonglong(stats.checked)).arg(qulonglong(stats.unresolved));
            if (stats.first)
                message+=QString("\nFirst unresolved layer %1.").arg(qulonglong(*stats.first+1));
            for (const auto& d : out.scene->diagnostics)
            {
                if (const auto* issue=std::get_if<SliceIssue>(&d.reason))
                {
                    if (*issue==SliceIssue::DegenerateFace)
                        message+=QString("\nDegenerate faces %1.").arg(qulonglong(d.count));
                    else if (*issue==SliceIssue::NumericOverflow)
                        message+="\nCoordinate or area outside the numeric range.";
                    else
                        message+="\nCheck mesh topology and orientation.";
                }
                else if (std::holds_alternative<slicer::scene::VolumeCheck>(d.reason))
                    message+="\nGeometry exceeds the print limits.";
                else
                    message+="\nCheck saved support placement.";
                if (message.size()>300) break;
            }
            result->setText(message);
        }
        // Retain one immutable capture for on-demand layer inspection.
        // No per-layer contours, images or GPU buffers are cached here.
        current=std::move(out);
    }

    void poll()
    {
        invalidate();
        if (!job.valid()) return;
        if (job.wait_for(std::chrono::seconds(0))!=std::future_status::ready)
        {
            const auto n=counters->total.load(std::memory_order_relaxed);
            if (n && !stop.stop_requested())
            {
                const auto count=counters->completed.load(std::memory_order_relaxed);
                progress->setRange(0,1000);
                progress->setValue(static_cast<int>(1000.0*double(count)/double(n)));
                result->setText(QString("Slicing. %1 of %2 layers.")
                    .arg(qulonglong(count)).arg(qulonglong(n)));
            }
            return;
        }
        if (input && !stop.stop_requested() && view.m_drag && view.m_drag->active)
            return;
        calculate->setEnabled(true);
        cancel->hide();
        progress->hide();
        const bool discard=stop.stop_requested() || !input;
        try
        {
            auto out=job.get();
            if (!discard && out.scene->revision==generation && input==readInput())
                publish(std::move(out));
        }
        catch (const slicer::slicing::SliceCancelled&) {}
        catch (const std::bad_alloc&)
        {
            if (!discard) result->setText("Insufficient memory. No result was saved.");
        }
        catch (const std::length_error&)
        {
            if (!discard) result->setText("Stack exceeds available container capacity. No result was saved.");
        }
        catch (const std::exception& ex)
        {
            if (!discard) result->setText("Slicing failed. "+QString::fromUtf8(ex.what()));
        }
        if (discard && input) result->setText("Cancelled. Scene preserved.");
        if (current) timer.start(150);
        else { timer.stop(); input.reset(); }
    }

public:
    StackPanel(Viewport& v,QWidget* parent) : QGroupBox("Layer stack",parent),view(v)
    {
        setObjectName("LayerStack");
        auto* layout=new QVBoxLayout(this);
        auto* form=new QFormLayout;
        form->setRowWrapPolicy(QFormLayout::WrapLongRows);
        height=new QLineEdit("0.05");
        height->setObjectName("StackHeight");
        form->addRow("Layer height (mm)",height);
        layout->addLayout(form);
        calculate=new QPushButton("Slice model");
        calculate->setObjectName("StartStack");
        cancel=new QPushButton("Cancel slicing");
        cancel->setObjectName("CancelStack");
        cancel->hide();
        layout->addWidget(calculate);
        layout->addWidget(cancel);
        progress=new QProgressBar;
        progress->setObjectName("StackProgress");
        progress->hide();
        layout->addWidget(progress);
        result=createValueLabel(this);
        result->setObjectName("StackResult");
        result->setText("Slice the model and saved supports.");
        layout->addWidget(result);
        connect(calculate,&QPushButton::clicked,this,[this]{ start(); });
        connect(cancel,&QPushButton::clicked,this,[this]
        {
            if (!job.valid()) return;
            stop.request_stop();
            cancel->setEnabled(false);
            result->setText("Cancelling...");
        });
        connect(&timer,&QTimer::timeout,this,[this]{poll();});
        connect(height,&QLineEdit::textChanged,this,[this]{invalidate();});
        connect(&v,&Viewport::modelReplaced,this,[this]{invalidate();});
        connect(&v,&Viewport::printVolumeChanged,this,[this]{invalidate();});
        connect(&v,&Viewport::transformStateChanged,this,[this]{invalidate();});
        connect(&v,&Viewport::supportsChanged,this,[this]{invalidate();});
    }
    ~StackPanel() override { stop.request_stop(); }
};

ModelInformationPanel::ModelInformationPanel(
    QWidget* parent, Viewport* viewport
)
    : QScrollArea(parent)
{
    // Preserve a stable identifier for graphical integration
    // tests and future interface state persistence.
    setObjectName(
        QStringLiteral("ModelInformationPanel")
    );

    // Adapt the content to the available sidebar dimensions.
    //
    // Scrollbars remain available when long filenames,
    // geometric properties or display scaling require
    // additional space.
    setWidgetResizable(true);

    // The surrounding tab widget provides the visual frame.
    // Avoid redundant borders inside the sidebar.
    setFrameShape(QFrame::NoFrame);

    auto* content = new QWidget(this);

    content->setMinimumWidth(230);

    auto* layout = new QFormLayout(content);

    layout->setContentsMargins(
        12, 12, 12, 12
    );

    layout->setHorizontalSpacing(12);

    layout->setVerticalSpacing(10);

    layout->setFormAlignment(
        Qt::AlignTop | Qt::AlignLeft
    );

    layout->setLabelAlignment(
        Qt::AlignLeft | Qt::AlignTop
    );

    layout->setFieldGrowthPolicy(
        QFormLayout::AllNonFixedFieldsGrow
    );

    // Wrap fields below their labels when the
    // available horizontal space becomes insufficient.
    layout->setRowWrapPolicy(
        QFormLayout::WrapLongRows
    );

    // =========================================================
    // MODEL INFORMATION FIELDS
    // =========================================================

    m_fileLabel =
        createValueLabel(content);

    m_formatLabel =
        createValueLabel(content);

    m_vertexCountLabel =
        createValueLabel(content);

    m_triangleCountLabel =
        createValueLabel(content);

    m_widthLabel =
        createValueLabel(content);

    m_depthLabel =
        createValueLabel(content);

    m_heightLabel =
        createValueLabel(content);

    layout->addRow(
        QStringLiteral("File:"),
        m_fileLabel
    );

    layout->addRow(
        QStringLiteral("Format:"),
        m_formatLabel
    );

    layout->addRow(
        QStringLiteral("Vertices:"),
        m_vertexCountLabel
    );

    layout->addRow(
        QStringLiteral("Triangles:"),
        m_triangleCountLabel
    );

    layout->addRow(
        QStringLiteral("Width (X):"),
        m_widthLabel
    );

    layout->addRow(
        QStringLiteral("Depth (Y):"),
        m_depthLabel
    );

    layout->addRow(
        QStringLiteral("Height (Z):"),
        m_heightLabel
    );

    if (viewport) layout->addRow(new StackPanel(*viewport,content));

    // Install the content widget only after its
    // layout and child widgets have been configured.
    setWidget(content);

    // The application starts without an imported model.
    setModel(nullptr);
}

// =============================================================
// MESH FORMAT REPRESENTATION
// =============================================================

QString ModelInformationPanel::formatName(
    slicer::io::MeshFormat format
)
{
    using slicer::io::MeshFormat;

    switch (format)
    {
        case MeshFormat::StlAscii:
            return QStringLiteral("ASCII STL");

        case MeshFormat::StlBinary:
            return QStringLiteral("Binary STL");

        case MeshFormat::Obj:
            return QStringLiteral("Wavefront OBJ");

        case MeshFormat::Unknown:
            return QStringLiteral("Unknown format");
    }

    return QStringLiteral("Unknown format");
}

// =============================================================
// MODEL INFORMATION UPDATE
// =============================================================

void ModelInformationPanel::setModel(
    const slicer::io::ImportedModel* model
)
{
    if (!model)
    {
        // Distinguish an empty scene from an imported
        // model containing valid zero-valued dimensions.
        m_fileLabel->setText(
            QStringLiteral("No model loaded")
        );

        const QString emptyValue =
            QStringLiteral("-");

        m_formatLabel->setText(emptyValue);

        m_vertexCountLabel->setText(emptyValue);

        m_triangleCountLabel->setText(emptyValue);

        m_widthLabel->setText(emptyValue);

        m_depthLabel->setText(emptyValue);

        m_heightLabel->setText(emptyValue);

        return;
    }

    const auto& imported =
        model->imported;

    const auto& dimensions =
        model->dimensions;

    // Preserve Unicode characters when converting the
    // native filesystem filename to a Qt display string.
    const QString fileName =
        QString::fromStdU16String(
            model->sourcePath.filename().u16string()
        );

    m_fileLabel->setText(fileName);

    // Display the detected format rather than inferring
    // it from the filename extension.
    m_formatLabel->setText(
        formatName(imported.format)
    );

    // Report counts from the original indexed mesh,
    // not the expanded graphical vertex buffer.
    m_vertexCountLabel->setText(
        QString::number(
            static_cast<qulonglong>(
                imported.mesh.vertexCount()
            )
        )
    );

    m_triangleCountLabel->setText(
        QString::number(
            static_cast<qulonglong>(
                imported.mesh.faceCount()
            )
        )
    );

    // Use cached geometric dimensions. No additional
    // traversal of the original vertex container is needed.
    m_widthLabel->setText(
        formatLength(dimensions.x)
    );

    m_depthLabel->setText(
        formatLength(dimensions.y)
    );

    m_heightLabel->setText(
        formatLength(dimensions.z)
    );
}