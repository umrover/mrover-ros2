#pragma once

#include "pch.hpp"

#include <QComboBox>
#include <QFormLayout>
#include <QHash>
#include <QPushButton>
#include <QSlider>
#include <QVector>

namespace mrover {

    // Describes a camera setting and its allowed range.
    struct CameraSetting {
        QString name;
        int minimum;
        int maximum;
        int value;
    };

    class CameraSettingsWidget : public QWidget {
        Q_OBJECT

        QComboBox* mCameraSelector;
        QFormLayout* mFormLayout;
        QPushButton* mApplyButton;

        struct SettingEditor {
            QString name;
            QSlider* slider;
            int originalValue;
        };

        QVector<SettingEditor> mEditors;
        QHash<QString, QVector<CameraSetting>> mSettings;

        void rebuildControls();

    public:
        explicit CameraSettingsWidget(QWidget* parent = nullptr);

        void setCameraControls(
            QString const& camera,
            QVector<CameraSetting> const& settings
        );

    signals:
        void settingChanged(
            QString camera,
            QString setting,
            int value
        );
    };

} // namespace mrover