#include "CameraSettingsWidget.hpp"

#include <QHBoxLayout>
#include <QLabel>
#include <QVBoxLayout>
#include <QDebug>

namespace mrover {

    CameraSettingsWidget::CameraSettingsWidget(QWidget* parent)
        : QWidget(parent) {

        auto* mainLayout = new QVBoxLayout(this);

        mCameraSelector = new QComboBox(this);
        mFormLayout = new QFormLayout();
        mApplyButton = new QPushButton("Apply", this);

        mainLayout->addWidget(new QLabel("Camera:", this));
        mainLayout->addWidget(mCameraSelector);
        mainLayout->addLayout(mFormLayout);
        mainLayout->addWidget(mApplyButton);
        mainLayout->addStretch();

        connect(mCameraSelector,
                QOverload<int>::of(&QComboBox::currentIndexChanged),
                this,
                [this](int) {
                    rebuildControls();
                });

        connect(mApplyButton, &QPushButton::clicked,
                this, [this]() {
            QString camera = mCameraSelector->currentText();

            for (auto& editor : mEditors) {
                int value = editor.slider->value();

                if (value == editor.originalValue) {
                    continue;
                }

                emit settingChanged(camera, editor.name, value);

                editor.originalValue = value;

                for (auto& setting : mSettings[camera]) {
                    if (setting.name == editor.name) {
                        setting.value = value;
                        break;
                    }
                }
            }
        });
    }

    void CameraSettingsWidget::setCameraControls(
        QString const& camera,
        QVector<CameraSetting> const& settings) {

        mSettings[camera] = settings;

        if (mCameraSelector->findText(camera) == -1) {
            mCameraSelector->addItem(camera);
        }

        if (mCameraSelector->currentText() == camera) {
            rebuildControls();
        }
    }

    void CameraSettingsWidget::rebuildControls() {

        while (auto* item = mFormLayout->takeAt(0)) {
            if (auto* widget = item->widget()) {
                delete widget;
            }
            delete item;
        }

        mEditors.clear();

        QString camera = mCameraSelector->currentText();

        if (!mSettings.contains(camera)) {
            return;
        }

        for (auto const& setting : mSettings[camera]) {

            auto* slider = new QSlider(Qt::Horizontal, this);
            slider->setRange(setting.minimum, setting.maximum);
            slider->setValue(setting.value);

            auto* valueLabel = new QLabel(
                QString::number(setting.value), this
            );

            auto* row = new QWidget(this);
            auto* rowLayout = new QHBoxLayout(row);
            rowLayout->setContentsMargins(0, 0, 0, 0);

            rowLayout->addWidget(slider);
            rowLayout->addWidget(valueLabel);

            connect(slider, &QSlider::valueChanged,
                    valueLabel,
                    [valueLabel](int value) {
                        valueLabel->setText(QString::number(value));
                    });

            mFormLayout->addRow(setting.name, row);

            mEditors.push_back({
                setting.name,
                slider,
                setting.value
            });
        }
    }

} // namespace mrover