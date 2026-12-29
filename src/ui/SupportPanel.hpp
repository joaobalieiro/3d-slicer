#pragma once

#include "Viewport.hpp"
#include "render/RenderMesh.hpp"
#include "render/SceneMatrices.hpp"

#include <QCheckBox>
#include <QComboBox>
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
                [this]
                {
                    discard("Changed. Preview before saving.");
                }
            );
        }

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
        form->addRow(spatial);
        connect(spatial, &QCheckBox::toggled, this, [this](bool enabled)
        {
            if (!anchor)
            {
                lastProfile.spatial = enabled;
            }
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
                load(std::nullopt);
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
                rebuild();
            }
        );

        // Changes to the scene require a new validation
        // before the pending definition can be committed.
        const auto changed = [this]
        {
            refreshStatus();

            if (!fixed->isChecked())
            {
                showBase();
            }

            if (v.m_supportPreview)
            {
                refreshPreview();
            }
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

    Profile lastProfile{
        1.8,
        0.55,
        0.25,
        0.35,
        0.65,
        0.75,
        0.25,
        24
    };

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

    /**
     * @brief Discards only the temporary geometry.
     * @param text Status message displayed to the user.
     */
    void discard(const QString& text)
    {
        v.m_supportPreview.reset();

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
        spatial->setChecked(p.spatial);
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
        bool suggest = false
    )
    {
        using namespace slicer::scene;

        try
        {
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