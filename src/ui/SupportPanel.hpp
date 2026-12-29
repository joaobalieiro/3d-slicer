#pragma once

#include "Viewport.hpp"
#include "render/RenderMesh.hpp"
#include "render/SceneMatrices.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QThreadPool>
#include <QTimer>
#include <QFormLayout>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QPushButton>
#include <QPlainTextEdit>
#include <QStringList>
#include <QScrollArea>
#include <QSlider>
#include <QSignalBlocker>
#include <QShortcut>
#include <QTabWidget>
#include <QVariant>
#include <QVBoxLayout>

#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <stop_token>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>

/**
 * @brief Provides manual support insertion and editing.
 *
 * The viewport owns committed support definitions.
 * This panel maintains temporary editing parameters
 * and validates candidates before confirmation.
 *
 * All geometric dimensions are expressed in millimeters.
 * Supports remain available during the current session.
 */
class SupportPanel final : public QScrollArea
{
    using Id = slicer::scene::SupportId;
    using Anchor = slicer::scene::SupportAnchor;
    using Profile = slicer::scene::SupportProfile;

public:
    /**
     * @brief Creates the support editor in the fixed sidebar.
     * @param view Viewport owning the active scene.
     * @param parent Parent widget.
     *
     * The viewport must outlive use of the editor.
     */
    explicit SupportPanel(
        Viewport& view,
        QTabWidget* parent = nullptr
    )
        : QScrollArea(parent),
          v(view),
          tabs(parent)
    {
        setWidgetResizable(true);

        auto* page = new QWidget;
        auto* layout = new QVBoxLayout(page);

        auto* help = new QLabel(
            "Shift-click the model to start a support. "
            "Select an ID to edit. Dimensions in mm."
        );

        help->setWordWrap(true);
        layout->addWidget(help);

        list = new QComboBox;
        layout->addWidget(list);

        auto* form = new QFormLayout;

        form->setRowWrapPolicy(
            QFormLayout::WrapLongRows
        );

        layout->addLayout(form);

        auto* cut = new QComboBox;
        cut->addItems({"Off", "Hide +X", "Hide -X", "Hide +Y",
                       "Hide -Y", "Hide +Z", "Hide -Z"});
        auto* depth = new QSlider(Qt::Horizontal);
        depth->setRange(0, 1000);
        depth->setValue(500);
        depth->setEnabled(false);
        form->addRow("Model cut (local)", cut);
        form->addRow("Cut position", depth);

        const auto updateCut = [this, cut, depth]
        {
            const int mode = cut->currentIndex();
            depth->setEnabled(mode > 0);
            v.m_cut = {};
            if (mode > 0 && v.m_object)
            {
                const auto box = v.m_object->localSurfaceBounds().value_or(
                    v.m_object->localBounds()
                );
                const auto a = box.minimum;
                const auto b = box.maximum;
                const double lo[]{a.x, a.y, a.z};
                const double hi[]{b.x, b.y, b.z};
                const int axis = (mode - 1) / 2;
                const float sign = mode % 2 ? 1.0f : -1.0f;
                const double x = std::lerp(lo[axis], hi[axis], depth->value() / 1000.0);
                if (std::abs(x) <= (std::numeric_limits<float>::max)())
                {
                    v.m_cut[axis] = sign;
                    v.m_cut[3] = -sign * static_cast<float>(x);
                }
                else
                {
                    cut->setCurrentIndex(0);
                }
            }
            v.update();
        };
        connect(cut, &QComboBox::currentIndexChanged, this, updateCut);
        connect(depth, &QSlider::valueChanged, this, updateCut);
        connect(&v, &Viewport::modelReplaced, this, [cut, depth]
        {
            cut->setCurrentIndex(0);
            depth->setValue(500);
        });

        sizes = new QComboBox;
        sizes->addItems({"Thin", "Medium", "Thick", "Custom"});
        sizes->setCurrentIndex(1);
        sizes->setToolTip("Starting dimensions in mm. Edit any dimension for a custom profile.");
        form->addRow("Support profile", sizes);

        layerHeight = new QDoubleSpinBox;
        layerHeight->setDecimals(3);
        layerHeight->setRange(0.001, 100.0);
        layerHeight->setSingleStep(0.01);
        layerHeight->setValue(0.05);
        layerHeight->setSuffix(" mm");
        layerHeight->setKeyboardTracking(false);
        form->addRow("Island check layer", layerHeight);

        scan = new QPushButton("Show islands");
        scan->setToolTip("Mark new model regions with no overlap on the preceding layer.");
        form->addRow(scan);
        islandText = new QLabel;
        islandText->setWordWrap(true);
        islandText->hide();
        form->addRow(islandText);
        islandNumber = new QSpinBox;
        islandNumber->setPrefix("Island ");
        islandNumber->setMinimum(1);
        islandNumber->setKeyboardTracking(false);
        islandNumber->hide();
        useIsland = new QPushButton("Use island");
        useIsland->hide();
        form->addRow(islandNumber, useIsland);
        routeNote = new QLabel;
        routeNote->setWordWrap(true);
        routeNote->hide();
        form->addRow(routeNote);
        routeTimer = new QTimer(this);
        routeTimer->setInterval(30);
        connect(routeTimer, &QTimer::timeout, this, [this] { receiveRoute(); });

        islandTimer = new QTimer(this);
        islandTimer->setInterval(60);
        connect(islandTimer, &QTimer::timeout, this, [this] { receiveIslands(); });
        connect(scan, &QPushButton::clicked, this, [this]
        {
            if (watching) clearIslands();
            else startIslands();
        });
        connect(layerHeight, &QDoubleSpinBox::valueChanged, this, [this]
        {
            if (watching) startIslands();
        });
        connect(islandNumber, &QSpinBox::valueChanged, this, [this](int n)
        {
            if (routeJob.valid()) discard("Island changed. Click Use island to start.");
            highlightIsland(n - 1);
        });
        connect(useIsland, &QPushButton::clicked, this, [this]
        {
            chooseIsland(islandNumber->value() - 1);
        });
        connect(&v, &Viewport::islandPicked, this, [this](int index)
        {
            chooseIsland(index);
        });

        const char* labels[]{
            "Foot radius",
            "Shaft radius",
            "Tip radius",
            "Foot height",
            "Foot taper",
            "Tip taper",
            "Tip height",
            "Segments",
            "Base X",
            "Base Y"
        };

        fixed = new QCheckBox("Fixed base XY");

        for (std::size_t i = 0; i < fields.size(); ++i)
        {
            if (i == 8)
            {
                form->addRow(fixed);
            }

            fields[i] = new QLineEdit;

            form->addRow(
                QString::fromLatin1(labels[i]),
                fields[i]
            );

            connect(
                fields[i],
                &QLineEdit::textEdited,
                this,
                [this, i]
                {
                    if (i < 8)
                    {
                        requestedSize.reset();
                        const QSignalBlocker block(sizes);
                        sizes->setCurrentIndex(3);
                    }
                    discard("Changed. Preview before saving.");
                }
            );
        }

        connect(sizes, &QComboBox::currentIndexChanged, this, [this](int index)
        {
            if (index < 0 || index >= 3) return;
            using namespace slicer::scene;
            requestedSize.reset();
            const auto dimensions = supportPreset(static_cast<SupportSize>(index));
            // Size does not change the base, the selected route or any joints.
            writeDimensions(dimensions);
            if (!v.m_supports.selected())
            {
                lastProfile = dimensions;
                lastProfile.spatial = spatial->isChecked();
            }
            if (anchor) run(false);
        });

        connect(
            fixed,
            &QCheckBox::toggled,
            this,
            [this](bool enabled)
            {
                fields[8]->setEnabled(enabled);
                fields[9]->setEnabled(enabled);

                discard("Base changed. Preview before saving.");
            }
        );

        // =====================================================
        // INTERMEDIATE JOINT EDITOR
        // =====================================================

        spatial = new QCheckBox("Spatial route");
        spatial->setToolTip("Use island can move the foot, fit the tip and add joints. "
                            "A saved support still requires confirmation.");
        form->addRow(spatial);
        tapered = new QCheckBox("Tapered contact");
        tapered->setToolTip("Finish the tip with a short cone to touch a curved surface "
                            "at the selected point. Tip radius is measured before the cone.");
        tapered->setEnabled(false);
        form->addRow(tapered);
        connect(tapered, &QCheckBox::toggled, this, [this](bool on)
        {
            requestedSize.reset();
            if (!anchor) lastProfile.taperedContact = on;
            discard("Contact changed. Preview before saving.");
        });
        connect(spatial, &QCheckBox::toggled, this, [this](bool enabled)
        {
            if (!anchor)
            {
                lastProfile.spatial = enabled;
            }
            requestedSize.reset();
            tapered->setEnabled(enabled);
            if (!enabled) tapered->setChecked(false);
            discard("Route mode changed. Preview before saving.");
        });

        joints = new QPlainTextEdit;

        joints->setPlaceholderText(
            "One X Y Z per line. Increasing Z in standard mode. "
            "Spatial mode adds foot and tip elbows."
        );

        joints->setMaximumHeight(100);

        form->addRow(
            "Joints (mm)",
            joints
        );

        connect(
            joints,
            &QPlainTextEdit::textChanged,
            this,
            [this]
            {
                discard(
                    "Route changed. Preview before saving."
                );
            }
        );

        auto* suggest = new QPushButton(
            "Suggest new route"
        );

        layout->addWidget(suggest);

        connect(
            suggest,
            &QPushButton::clicked,
            this,
            [this]
            {
                run(false, true);
            }
        );

        auto* preview = new QPushButton("Preview");

        save = new QPushButton("Add support");

        auto* cancel = new QPushButton("Cancel");

        remove = new QPushButton("Delete support");

        heightNotice = new QLabel;
        heightNotice->setWordWrap(true);
        heightNotice->setStyleSheet(
            "QLabel { color: #262000; background: #ffe04a; padding: 7px; border-radius: 4px; }"
        );
        heightNotice->hide();
        layout->addWidget(heightNotice);

        for (auto* button : {preview, save, cancel, remove})
        {
            layout->addWidget(button);
        }

        message = new QLabel;
        message->setWordWrap(true);

        layout->addWidget(message);
        layout->addStretch();

        setWidget(page);

        // Synchronize the numerical editor after direct
        // manipulation and history restoration.
        connect(
            &v,
            &Viewport::supportsChanged,
            this,
            [this](bool open)
            {
                rebuild();

                if (open && tabs)
                {
                    tabs->setCurrentWidget(this);
                }
            }
        );

        connect(&v, &Viewport::supportPreviewChanged, this, [this]
        {
            cancelRoute();
            if (v.m_grab)
            {
                save->setEnabled(false);
            }
            else if (v.m_supportPreview)
            {
                synchronizeEditor(*v.m_supportPreview);
                refreshPreview();
            }
        });

        // Select an existing support or start a new one.
        connect(
            list,
            &QComboBox::activated,
            this,
            [this](int index)
            {
                const auto id =
                    list->itemData(index).toULongLong();

                load(
                    id
                        ? std::optional<Id>{id}
                        : std::nullopt
                );
            }
        );

        // A viewport pick begins a new insertion.
        connect(
            &v,
            &Viewport::supportPicked,
            this,
            [this](const Anchor& target)
            {
                // Preserve the user's current dimensions across a new surface pick.
                std::array<QString, 8> dimensions;
                for (std::size_t i = 0; i < dimensions.size(); ++i)
                    dimensions[i] = fields[i]->text();
                const int size = sizes->currentIndex();
                const bool mode = spatial->isChecked();
                const bool cone = tapered->isChecked();
                const auto preferred = requestedSize;
                load(std::nullopt);
                {
                    const QSignalBlocker holdSize(sizes);
                    const QSignalBlocker holdMode(spatial);
                    sizes->setCurrentIndex(size);
                    spatial->setChecked(mode);
                    const QSignalBlocker holdCone(tapered);
                    tapered->setEnabled(mode);
                    tapered->setChecked(mode && cone);
                    requestedSize = preferred;
                    for (std::size_t i = 0; i < dimensions.size(); ++i)
                        fields[i]->setText(dimensions[i]);
                }
                v.m_node = 0;
                if (v.m_objectSelected)
                {
                    v.m_objectSelected = false;
                    emit v.transformStateChanged();
                }

                anchor = target;

                showBase();

                run(false);
            }
        );

        connect(
            preview,
            &QPushButton::clicked,
            this,
            [this]
            {
                run(false);
            }
        );

        connect(
            save,
            &QPushButton::clicked,
            this,
            [this]
            {
                run(true);
            }
        );

        connect(
            remove,
            &QPushButton::clicked,
            this,
            [this]
            {
                try
                {
                    if (
                        v.m_object &&
                        v.m_supports.selected() &&
                        v.m_history.change(
                            v.m_supports,
                            std::nullopt,
                            *v.m_object,
                            v.m_scene
                        )
                    )
                    {
                        rebuild();

                        v.setFocus();
                    }
                }
                catch (const std::exception& e)
                {
                    discard(
                        QString::fromUtf8(e.what())
                    );
                }
            }
        );

        // Restore the committed definition or clear
        // an uncommitted insertion.
        const auto revert = [this]
        {
            load(v.m_supports.selected());
        };

        connect(
            cancel,
            &QPushButton::clicked,
            this,
            revert
        );

        connect(
            &v,
            &Viewport::supportCancelled,
            this,
            revert
        );

        auto* esc = new QShortcut(
            QKeySequence(QStringLiteral("Esc")),
            this
        );

        esc->setContext(
            Qt::WidgetWithChildrenShortcut
        );

        connect(
            esc,
            &QShortcut::activated,
            this,
            revert
        );

        connect(
            &v,
            &Viewport::modelReplaced,
            this,
            [this]
            {
                clearIslands();
                rebuild();
            }
        );

        // Changes to the scene require a new validation
        // before the pending definition can be committed.
        const auto changed = [this]
        {
            if (routeJob.valid()) discard("Scene changed. Choose a route again.");
            refreshStatus();

            if (!fixed->isChecked())
            {
                showBase();
            }

            if (v.m_supportPreview)
            {
                refreshPreview();
            }
            else
            {
                savedHeightNotice();
            }
            updateIslandInputs();
        };

        connect(
            &v,
            &Viewport::printVolumeChanged,
            this,
            changed
        );

        connect(
            &v,
            &Viewport::transformStateChanged,
            this,
            changed
        );

        write(lastProfile);

        rebuild();
    }

    ~SupportPanel() override
    {
        routeStop.request_stop();
        islandStop.request_stop();
    }

private:
    /**
     * @brief Formats a finite millimeter value for decimal round trips.
     * @param value Dimension or coordinate in mm.
     * @return Shortest representation accepted by the C-locale parser.
     */
    static QString millimeters(double value)
    {
        return QLocale::c().toString(value, 'g', QLocale::FloatingPointShortest);
    }

    Profile lastProfile = slicer::scene::supportPreset(slicer::scene::SupportSize::Medium);

    Viewport& v;
    QTabWidget* tabs;

    QComboBox* list;
    QCheckBox* fixed;
    QCheckBox* spatial;

    QPlainTextEdit* joints;

    std::array<QLineEdit*, 10> fields{};

    QPushButton* save;
    QPushButton* remove;

    QLabel* message;

    std::optional<Anchor> anchor;

    using Solid = slicer::slicing::SliceSolid;
    using Report = slicer::slicing::IslandReport;
    QComboBox* sizes;
    QLabel* heightNotice;
    QPushButton* scan;
    QDoubleSpinBox* layerHeight;
    QSpinBox* islandNumber;
    QPushButton* useIsland;
    QLabel* islandText;
    QTimer* islandTimer;
    QString islandSummary;
    bool watching = false;
    std::stop_source islandStop;
    std::future<Report> islandJob;
    slicer::math::Matrix4 islandPose;
    std::vector<Solid> savedBodies;

    using Route = std::optional<slicer::scene::Support>;
    QCheckBox* tapered;
    QTimer* routeTimer;
    QLabel* routeNote;
    std::stop_source routeStop;
    struct RouteResult { Route solution, conflict; };
    std::future<RouteResult> routeJob;
    std::optional<Profile> requestedSize;

    void cancelRoute()
    {
        routeStop.request_stop();
        routeTimer->stop();
        routeJob = {};
        routeNote->hide();
    }

    void startRoute(slicer::scene::Support draft, bool island)
    {
        if (!v.m_model || !v.m_object) return;
        cancelRoute();
        routeStop = std::stop_source{};
        if (island)
        {
            // Do not ratchet down the preferred size on successive islands.
            if (!requestedSize) requestedSize = draft.profile();
            draft = slicer::scene::Support(draft.anchor(), slicer::scene::ProjectedBase{},
                                           *requestedSize);
        }
        std::optional<slicer::slicing::MeshIsland> target;
        if (island)
            target = v.m_islands.at(static_cast<std::size_t>(islandNumber->value()-1));
        auto task = std::make_shared<std::packaged_task<RouteResult()>>(
            [model = v.m_model, owner = *v.m_object, group = v.m_supports,
             scene = v.m_scene, ignore = v.m_supports.selected(),
             target, height = layerHeight->value(),
             seed = std::move(draft), stop = routeStop.get_token()]
            {
                (void)model; // Own the borrowed mesh until the search exits.
                using namespace slicer::slicing;
                RouteResult answer;
                const auto bounds = owner.surfaceBounds();
                if (!bounds) return answer;
                const LayerPlan plan(bounds->maximum.z, height);
                answer.solution = group.routeIsland(seed, owner, scene, stop, ignore,
                    [&](const slicer::scene::SupportResult& body)
                    {
                        return !target || reachesIsland(body,plan,*target,stop);
                    }, &answer.conflict);
                return answer;
            });
        routeJob = task->get_future();
        QThreadPool::globalInstance()->start([task] { (*task)(); });
        save->setEnabled(false);
        routeNote->setText("Finding an ascending route to the plate...");
        routeNote->show();
        message->setText(routeNote->text());
        routeTimer->start();
    }

    void receiveRoute()
    {
        if (!routeJob.valid() ||
            routeJob.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
            return;
        routeTimer->stop();
        try
        {
            auto result = routeJob.get();
            auto& route = result.solution;
            if (!v.m_object || !anchor || v.m_grab || !spatial->isChecked())
                return cancelRoute();
            if (!route)
            {
                if (!v.m_supportPreview && result.conflict)
                {
                    v.m_supportPreview = std::move(result.conflict);
                    v.m_node = 0;
                    synchronizeEditor(*v.m_supportPreview);
                }
                if (v.m_supportPreview) refreshPreview();
                const auto note = save->isEnabled()
                    ? "No new ascending route found. Previous preview retained."
                    : "No clear route found. Adjust the gizmo, dimensions or model pose.";
                routeNote->setText(note);
                message->setText(note);
                return;
            }
            const auto& p = route->profile();
            constexpr auto bytes = slicer::render::RenderMesh::bytesPerTriangle;
            if (p.segments > (std::numeric_limits<int>::max)() / bytes / 2 /
                             (8 + p.bends.size()))
                return discard("Route exceeds the GPU buffer capacity.");
            if (route->anchor().faceIndex() != anchor->faceIndex() ||
                route->anchor().weights() != anchor->weights() ||
                !route->anchor().worldPoint(*v.m_object))
                return discard("Contact changed. Select the island again.");
            v.m_supportPreview = std::move(*route);
            v.m_node = 0;
            synchronizeEditor(*v.m_supportPreview);
            refreshPreview(); // Revalidate against the live scene.
            if (!save->isEnabled())
            {
                routeNote->setText(message->text());
                return;
            }
            const auto& chosen = v.m_supportPreview->profile();
            const auto note = QString("Clear route. %1 extra joint(s). Shaft radius %2 mm. "
                                      "Review the fit and click %3.")
                .arg(static_cast<qulonglong>(chosen.bends.size()))
                .arg(millimeters(chosen.shaftRadius)).arg(save->text());
            message->setText(note);
            routeNote->setText(note);
        }
        catch (const std::exception& e)
        {
            discard(QString::fromUtf8(e.what()));
        }
    }

    void clearIslands(const QString& reason = {})
    {
        if (routeJob.valid()) discard("Route cancelled.");
        routeNote->hide();
        watching = false;
        islandStop.request_stop();
        islandTimer->stop();
        islandJob = {};
        savedBodies.clear();
        v.m_islands.clear();
        v.m_islandIndex = -1;
        v.projectIslands();
        v.update();
        scan->setText("Show islands");
        islandText->setText(reason);
        islandText->setVisible(!reason.isEmpty());
        islandNumber->hide();
        useIsland->hide();
    }

    // Read support caches only on the GUI thread. Never include a draft.
    std::vector<Solid> coverage() const
    {
        using namespace slicer::scene;
        std::vector<Solid> solids;
        for (const auto& [id, item] : v.m_supports.items())
        {
            if (v.m_supports.status(id, *v.m_object, v.m_scene) != Support::Approach::Clear)
                continue;
            const auto body = item.evaluate(*v.m_object, v.m_scene);
            if (body.ready()) solids.push_back({{1, id}, body.mesh, body.bounds});
        }
        return solids;
    }

    void startIslands()
    {
        clearIslands();
        if (!v.m_object || !v.m_model)
            return clearIslands("Open a model to inspect islands.");
        try
        {
            watching = true;
            islandPose = v.m_object->transform().modelMatrix();
            savedBodies = coverage();
            islandStop = std::stop_source{};
            // The shared model owns the mesh borrowed by the pose snapshot.
            // Neither the panel nor any other widget is captured by this task.
            auto task = std::make_shared<std::packaged_task<Report()>>(
                [model = v.m_model, object = *v.m_object, bodies = savedBodies,
                 height = layerHeight->value(), stop = islandStop.get_token()]
                {
                    (void)model;
                    return slicer::slicing::findMeshIslands(object, bodies, height, stop);
                }
            );
            islandJob = task->get_future();
            QThreadPool::globalInstance()->start([task] { (*task)(); });
            scan->setText("Cancel island check");
            islandText->setText("Comparing layers from the build plate...");
            islandText->show();
            islandTimer->start();
        }
        catch (const std::exception& e)
        {
            clearIslands(QString::fromUtf8(e.what()));
        }
    }

    void updateIslandInputs()
    {
        if (!watching) return;
        if (!v.m_object || islandPose.elements() != v.m_object->transform().modelMatrix().elements())
            return clearIslands("Pose changed. Run Show islands again.");
        const auto now = coverage();
        const auto same = [](const Solid& a, const Solid& b)
        {
            return a.origin == b.origin && a.mesh == b.mesh;
        };
        if (!std::equal(now.begin(), now.end(), savedBodies.begin(), savedBodies.end(), same))
            startIslands();
    }

    void receiveIslands()
    {
        if (!watching || !islandJob.valid() ||
            islandJob.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
            return;
        islandTimer->stop();
        try
        {
            auto result = islandJob.get();
            if (result.cancelled) return clearIslands();
            if (result.points.size() > static_cast<std::size_t>((std::numeric_limits<int>::max)()))
                return clearIslands("Too many contacts to display.");
            v.m_islands = std::move(result.points);
            scan->setText("Hide islands");
            islandSummary = QString("%1 new island(s) across %2 sampled layers.")
                .arg(static_cast<qulonglong>(v.m_islands.size()))
                .arg(static_cast<qulonglong>(result.layers));
            if (result.unresolvedLayers || result.unresolvedPoints)
            {
                islandSummary += QString(" Partial check. Unresolved transitions: %1. Unbound contacts: %2.")
                    .arg(static_cast<qulonglong>(result.unresolvedLayers))
                    .arg(static_cast<qulonglong>(result.unresolvedPoints));
            }
            islandText->setText(islandSummary);
            if (!v.m_islands.empty())
            {
                const QSignalBlocker block(islandNumber);
                islandNumber->setRange(1, static_cast<int>(v.m_islands.size()));
                islandNumber->setValue(1);
                islandNumber->show();
                useIsland->show();
                highlightIsland(0);
            }
        }
        catch (const std::exception& e)
        {
            clearIslands(QString::fromUtf8(e.what()));
        }
    }

    void highlightIsland(int index)
    {
        if (index < 0 || static_cast<std::size_t>(index) >= v.m_islands.size()) return;
        v.m_islandIndex = index;
        const auto& marker = v.m_islands[index];
        islandText->setText(islandSummary +
            QString(" Layer %1, Z %2 mm. Click a cyan point or use the selected island.")
                .arg(static_cast<qulonglong>(marker.layer + 1))
                .arg(marker.point.z, 0, 'f', 3));
        v.projectIslands();
        v.update();
    }

    void chooseIsland(int index)
    {
        if (index < 0 || static_cast<std::size_t>(index) >= v.m_islands.size()) return;
        const auto target = v.m_islands[index].anchor;
        islandNumber->setValue(index + 1);
        emit v.supportPicked(target);
        if (spatial->isChecked()) run(false, true, true);
    }

    void showHeightNotice(const slicer::scene::Support& item, bool clear)
    {
        heightNotice->hide();
        if (!clear || !v.m_object) return;
        const auto body = item.evaluate(*v.m_object, v.m_scene);
        if (!body.aboveContact()) return;
        heightNotice->setText(
            QString("Warning: the support reaches Z %1 mm, above its contact at Z %2 mm. "
                    "The higher section prints later. The contact may be unsupported when it forms. "
                    "You can still save this support.")
                .arg(millimeters(body.bounds.maximum.z))
                .arg(millimeters(body.placement.axis->contact.z)));
        heightNotice->show();
    }

    void savedHeightNotice()
    {
        const auto id = v.m_supports.selected();
        heightNotice->hide();
        if (id && v.m_object)
            showHeightNotice(v.m_supports.items().at(*id),
                v.m_supports.status(*id, *v.m_object, v.m_scene) ==
                    slicer::scene::Support::Approach::Clear);
    }

    /**
     * @brief Discards only the temporary geometry.
     * @param text Status message displayed to the user.
     */
    void discard(const QString& text)
    {
        cancelRoute();
        v.m_supportPreview.reset();
        heightNotice->hide();

        save->setEnabled(false);

        message->setText(text);

        v.update();
    }

    /**
     * @brief Loads geometric dimensions into the editor.
     * @param p Support profile expressed in millimeters.
     */
    void write(const Profile& p)
    {
        const QSignalBlocker blockTip(tapered);
        spatial->setChecked(p.spatial);
        tapered->setEnabled(p.spatial);
        tapered->setChecked(p.spatial && p.taperedContact);
        QStringList lines;

        for (const auto& b : p.bends)
        {
            lines <<
                millimeters(b.x) + " " +
                millimeters(b.y) + " " +
                millimeters(b.z);
        }

        joints->setPlainText(
            lines.join('\n')
        );

        writeDimensions(p);
        const QSignalBlocker block(sizes);
        int index = 3;
        for (int i = 0; i < 3; ++i)
        {
            using namespace slicer::scene;
            const auto preset = supportPreset(static_cast<SupportSize>(i));
            if (p.footRadius == preset.footRadius && p.shaftRadius == preset.shaftRadius &&
                p.tipRadius == preset.tipRadius && p.footHeight == preset.footHeight &&
                p.footTaperHeight == preset.footTaperHeight &&
                p.tipTaperHeight == preset.tipTaperHeight &&
                p.tipHeight == preset.tipHeight && p.segments == preset.segments)
                index = i;
        }
        sizes->setCurrentIndex(index);
    }

    void writeDimensions(const Profile& p)
    {
        const double values[]{
            p.footRadius,
            p.shaftRadius,
            p.tipRadius,
            p.footHeight,
            p.footTaperHeight,
            p.tipTaperHeight,
            p.tipHeight
        };

        for (std::size_t i = 0; i < 7; ++i)
        {
            fields[i]->setText(
                millimeters(values[i])
            );
        }

        fields[7]->setText(
            QString::number(
                static_cast<qulonglong>(p.segments)
            )
        );
    }

    /**
     * @brief Displays the projected base coordinates
     *        of the current surface anchor.
     */
    void showBase()
    {
        if (anchor && v.m_object)
        {
            if (const auto point =
                    anchor->worldPoint(*v.m_object))
            {
                fields[8]->setText(
                    millimeters(point->x)
                );

                fields[9]->setText(
                    millimeters(point->y)
                );
            }
        }
    }

    /**
     * @brief Rebuilds the support selector.
     *
     * Existing support identifiers remain stable.
     * Requires O(S) entries for S committed supports.
     */
    void rebuild()
    {
        list->clear();

        list->addItem("New support");

        for (const auto& entry : v.m_supports.items())
        {
            const auto id =
                static_cast<qulonglong>(entry.first);

            list->addItem(
                QString("Support #%1").arg(id),
                QVariant::fromValue(id)
            );
        }

        load(v.m_supports.selected());
        refreshStatus();
        updateIslandInputs();
    }

    /**
     * @brief Reports support conflicts without changing
     *        selection or pending edits.
     *
     * Uses cached geometry and collision results
     * whenever the object pose remains unchanged.
     */
    void refreshStatus()
    {
        using Approach = slicer::scene::Support::Approach;

        int row = 1;
        int conflicts = 0;

        for (const auto& entry : v.m_supports.items())
        {
            const auto id = entry.first;

            const auto path = v.m_object
                ? v.m_supports.status(
                    id,
                    *v.m_object,
                    v.m_scene
                )
                : Approach::Invalid;

            auto label = QString("Support #%1").arg(
                static_cast<qulonglong>(id)
            );

            if (path != Approach::Clear)
            {
                ++conflicts;

                if (path == Approach::WrongSide)
                {
                    label += " - wrong side";
                }
                else if (path == Approach::Blocked)
                {
                    label += " - blocked";
                }
                else if (path == Approach::ModelHit)
                {
                    label += " - model collision";
                }
                else if (path == Approach::SelfHit)
                {
                    label += " - self collision";
                }
                else if (path == Approach::PeerHit)
                {
                    label += " - support collision";
                }
                else
                {
                    label += " - invalid";
                }
            }

            else if (entry.second.evaluate(*v.m_object, v.m_scene).aboveContact())
            {
                label += " - above contact";
            }

            // Preserve the selected item and avoid
            // unnecessary changes to the combo box.
            if (list->itemText(row) != label)
            {
                list->setItemText(row, label);
            }

            ++row;
        }

        const int index = tabs
            ? tabs->indexOf(this)
            : -1;

        if (index >= 0)
        {
            const auto title = conflicts
                ? QString("Supports (!%1)").arg(conflicts)
                : QStringLiteral("Supports");

            if (tabs->tabText(index) != title)
            {
                tabs->setTabText(index, title);
            }
        }
    }

    /**
     * @brief Selects an existing support or starts insertion.
     * @param id Stable support identifier, or std::nullopt.
     *
     * Uncommitted changes are discarded when switching
     * between support definitions.
     */
    void load(std::optional<Id> id)
    {
        if (id != v.m_supports.selected())
        {
            v.m_node = 0;
        }

        if (!v.m_supports.select(id))
        {
            return;
        }

        // A selected support owns the active gizmo.
        if (id && v.m_objectSelected)
        {
            v.m_objectSelected = false;

            emit v.transformStateChanged();
        }

        anchor.reset();

        fixed->setChecked(false);

        fields[8]->clear();
        fields[9]->clear();

        fields[8]->setEnabled(false);
        fields[9]->setEnabled(false);

        remove->setEnabled(id.has_value());

        save->setText(
            id ? "Apply changes" : "Add support"
        );

        if (!id)
        {
            list->setCurrentIndex(0);

            write(lastProfile);

            discard("Shift-click a surface to start.");

            return;
        }

        list->setCurrentIndex(
            list->findData(
                QVariant::fromValue(
                    static_cast<qulonglong>(*id)
                )
            )
        );

        synchronizeEditor(v.m_supports.items().at(*id));
        discard("Selected. Preview changes before applying.");
        savedHeightNotice();
    }

    /// Programmatic field updates must not trigger the manual-edit discard slots.
    void synchronizeEditor(const slicer::scene::Support& item)
    {
        const QSignalBlocker blockMode(spatial);
        const QSignalBlocker blockJoints(joints);
        const QSignalBlocker blockBase(fixed);

        anchor = item.anchor();
        write(item.profile());

        const auto* xy = std::get_if<slicer::scene::FixedBase>(&item.base());
        fixed->setChecked(xy != nullptr);
        fields[8]->setEnabled(xy != nullptr);
        fields[9]->setEnabled(xy != nullptr);
        if (xy)
        {
            fields[8]->setText(millimeters(xy->x));
            fields[9]->setText(millimeters(xy->y));
        }
        else
        {
            showBase();
        }
    }

    /// Only confirmation depends on clearance. Routing and editing stay available.
    void refreshPreview()
    {
        using namespace slicer::scene;
        using Path = Support::Approach;
        if (!v.m_supportPreview || !v.m_object || !v.m_scene.printVolume())
        {
            return discard("Apply print limits and Shift-click the model.");
        }
        const auto& draft = *v.m_supportPreview;
        const auto path = v.m_supports.check(
            draft, *v.m_object, v.m_scene, v.m_supports.selected()
        );
        save->setEnabled(!v.m_grab && path == Path::Clear);
        showHeightNotice(draft, path == Path::Clear);

        QString reason;
        switch (path)
        {
        case Path::Clear:
            message->setText("No collision detected. Ready to save.");
            v.update();
            return;
        case Path::SelfHit:
            reason = "Self collision.";
            break;
        case Path::ModelHit:
            reason = "Model collision.";
            break;
        case Path::PeerHit:
            reason = "Support collision.";
            break;
        case Path::WrongSide:
            reason = "Wrong side of the surface.";
            break;
        case Path::Blocked:
            reason = "Blocked route.";
            break;
        case Path::Invalid:
        {
            const auto body = draft.evaluate(*v.m_object, v.m_scene);
            if (body.placement.status == BaseStatus::FootOutsidePlate)
                reason = "The foot extends beyond the bed.";
            else if (body.status == BodyStatus::OutsideVolume ||
                     body.placement.status == BaseStatus::ContactOutsideVolume)
                reason = "The support exceeds the print volume.";
            else
                reason = "Invalid support geometry.";
            break;
        }
        }
        message->setText(reason + " Adjust the gizmo or use Suggest new route.");
        v.update();
    }

    /**
     * @brief Reads a finite floating-point value.
     * @param i Editor field index.
     * @return Parsed dimension or coordinate.
     * @throws std::invalid_argument For invalid input.
     *
     * Both decimal commas and points are accepted.
     */
    double number(std::size_t i) const
    {
        bool ok = false;

        const double value =
            fields[i]->text()
                .trimmed()
                .replace(',', '.')
                .toDouble(&ok);

        if (!ok || !std::isfinite(value))
        {
            throw std::invalid_argument(
                "Enter finite dimensions and coordinates."
            );
        }

        return value;
    }

    /**
     * @brief Validates and previews or commits a support.
     * @param commit True to modify the committed collection.
     *
     * Checks profile dimensions, platform containment,
     * contact direction and centerline intersections.
     *
     * @param suggest Search for a replacement route
     *        without committing.
     *
     * Checks every solid section of the proposed route.
     */
    void run(
        bool commit,
        bool suggest = false,
        bool island = false
    )
    {
        using namespace slicer::scene;

        try
        {
            cancelRoute();
            if (!anchor ||
                !v.m_object ||
                !v.m_scene.printVolume())
            {
                return discard(
                    "Apply print limits and Shift-click the model."
                );
            }

            bool ok = false;

            const auto n =
                fields[7]->text()
                    .trimmed()
                    .toULongLong(&ok);

            constexpr auto bytes =
                slicer::render::RenderMesh::bytesPerTriangle;

            if (!ok ||
                n < 3 ||
                n > (std::numeric_limits<int>::max)()
                    / bytes / 12)
            {
                return discard(
                    "Invalid segment count for the GPU buffer."
                );
            }

            Profile profile{
                number(0),
                number(1),
                number(2),
                number(3),
                number(4),
                number(5),
                number(6),
                static_cast<std::size_t>(n)
            };
            profile.spatial = spatial->isChecked();
            profile.taperedContact = profile.spatial && tapered->isChecked();

            // =================================================
            // MANUAL JOINT COORDINATES
            // =================================================

            if (!suggest)
            {
                const auto lines =
                    joints->toPlainText().split('\n');

                for (const auto& line : lines)
                {
                    const auto row = line.simplified();

                    if (row.isEmpty())
                    {
                        continue;
                    }

                    const auto xyz = row.split(' ');

                    if (xyz.size() != 3)
                    {
                        return discard(
                            "Enter X Y Z separated by spaces."
                        );
                    }

                    const auto read = [&](int i)
                    {
                        bool valid = false;

                        auto token = xyz.at(i);

                        const double value =
                            token.replace(',', '.')
                                .toDouble(&valid);

                        if (!valid || !std::isfinite(value))
                        {
                            throw std::invalid_argument(
                                "Invalid joint coordinate."
                            );
                        }

                        return value;
                    };

                    profile.bends.push_back({
                        read(0),
                        read(1),
                        read(2)
                    });
                }
            }

            // =================================================
            // GPU CAPACITY FOR THE COMPLETE ROUTE
            // =================================================

            const auto rings =
                (profile.spatial ? 8 : 6) + (suggest ? 1 : profile.bends.size());

            if (n > (std::numeric_limits<int>::max)()
                    / bytes / 2 / rings)
            {
                return discard(
                    "Route exceeds the GPU buffer capacity."
                );
            }

            SupportBase base{};

            if (fixed->isChecked())
            {
                base = FixedBase{
                    number(8),
                    number(9)
                };
            }

            Support draft(
                *anchor,
                base,
                profile
            );

            const auto& owner = *v.m_object;

            // =================================================
            // ROUTE SUGGESTION
            // =================================================

            if (island) return startRoute(std::move(draft), true);
            if (suggest)
            {
                auto route = v.m_supports.suggest(
                    draft,
                    owner,
                    v.m_scene,
                    v.m_supports.selected()
                );

                if (!route)
                {
                    if (profile.spatial && v.m_model) return startRoute(std::move(draft), false);
                    message->setText(
                        "No sampled route passed. Adjust the gizmo or try manual joints."
                    );
                    return;
                }

                v.m_supportPreview = std::move(*route);
                v.m_node = 0;
                synchronizeEditor(*v.m_supportPreview);
                refreshPreview();
                if (save->isEnabled())
                {
                    message->setText("Suggested route. Review and save.");
                }
                return;
            }

            // =================================================
            // MANUAL ROUTE VALIDATION
            // =================================================

            const auto point = anchor->worldPoint(owner);

            if (point &&
                !profile.validBends(point->z))
            {
                return discard(
                    profile.spatial ? "Use finite joints above the bed."
                                    : "Use increasing Z between the two tapers."
                );
            }

            if (!slicer::render::supportDisplayMesh(draft, owner, v.m_scene))
            {
                if (!point)
                {
                    return discard(
                        "Previous model. Delete this support or start a new one."
                    );
                }
                return discard(
                    "Check dimensions and leave enough room between turns."
                );
            }

            // Recheck on confirmation as well as on every completed edit.
            if (!commit || v.m_grab || v.m_supports.check(
                    draft, owner, v.m_scene, v.m_supports.selected()
                ) != Support::Approach::Clear)
            {
                v.m_supportPreview = std::move(draft);
                refreshPreview();
                return;
            }

            // Numerical and graphical operations share
            // the same transactional history.
            if (!v.m_history.change(
                    v.m_supports,
                    std::move(draft),
                    owner,
                    v.m_scene
                ))
            {
                return discard(
                    "Support change rejected."
                );
            }

            v.setFocus();

            // Reuse geometric dimensions for the next
            // insertion without copying world-space joints.
            profile.bends.clear();

            lastProfile = std::move(profile);

            rebuild();

            message->setText(
                "Support saved in this session."
            );
        }
        catch (const std::exception& error)
        {
            discard(
                QString::fromUtf8(error.what())
            );
        }
    }
};