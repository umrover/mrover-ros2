#include "MoveCameraPopup.hpp"
#include "CameraClientMainWindow.hpp"
#include <format>
#include <qapplication.h>
#include <qboxlayout.h>
#include <qdebug.h>
#include <qdialog.h>
#include <qglobal.h>
#include <qlabel.h>
#include <qlayoutitem.h>
#include <qpushbutton.h>
#include <qwidget.h>

#include <qwindowdefs.h>
#include <utility>

#include <utility>

namespace mrover {

    MoveCameraPopup::MoveCameraPopup(std::string const& cameraName, std::string const& pipeline, QWidget* parent)
        : QDialog(parent) {
        layout = new QVBoxLayout(this);
        widget = new QWidget(this);
        std::string const labelString = std::format("Move '{}' to...", cameraName);
        nameLabel = new QLabel(QString::fromStdString(labelString), this);

        layout->addWidget(nameLabel);

        // Get main windows (excluding calling window)
        for (auto const& widget: QApplication::topLevelWidgets()) {
            if (auto a = dynamic_cast<CameraClientMainWindow*>(widget)) {
                if (widget != parent->window()) {
                    mainWindows.push_back(dynamic_cast<CameraClientMainWindow*>(widget));
                }
            }
        }

        // Add buttons for windows
        for (auto const& window: mainWindows) {
            auto* current_button = new MoveToWindowButton(window->windowTitle(), cameraName, pipeline, this);

            layout->addWidget(current_button);
            connect(current_button, &MoveToWindowButton::pressed, window, [this, cameraName]() {
                sendPressed(cameraName);
                accept();
                deleteLater();
            });
            connect(current_button, &MoveToWindowButton::createRequested, window, &CameraClientMainWindow::fullCreateCamera);

            move_buttons.push_back(current_button);
        }

        line = new QFrame(this);
        line->setGeometry(QRect(320, 150, 118, 3));
        line->setFrameShape(QFrame::HLine);
        layout->addWidget(line);

        // Add new window text edit (pressing enter or clicking button will accept)
        new_window_text_edit = new QLineEdit("New window name", this);
        layout->addWidget(new_window_text_edit);
        connect(new_window_text_edit, &QLineEdit::returnPressed, this, [this, cameraName, pipeline]() {
            auto const window = createNewWindow(new_window_text_edit->text());
            sendPressed(cameraName);
            window->fullCreateCamera(cameraName, pipeline);
            accept();
            deleteLater();
        });

        // Accept button
        new_window_button = new MoveToWindowButton("New Window (+)", cameraName, pipeline, this);
        layout->addWidget(new_window_button);
        connect(new_window_button, &MoveToWindowButton::pressed, this, [this, cameraName, pipeline]() {
            auto const window = createNewWindow(new_window_text_edit->text());
            sendPressed(cameraName);
            window->fullCreateCamera(cameraName, pipeline);
            accept();
            deleteLater();
        });

        layout->addStretch();
        setLayout(layout);
    }

    void MoveCameraPopup::sendPressed(std::string name) {
        emit pressed(std::move(name));
    }

    auto MoveCameraPopup::createNewWindow(QString const& name) -> CameraClientMainWindow* {
        auto new_window = new CameraClientMainWindow();
        new_window->setWindowTitle(name);
        new_window->setMinimumSize(1280, 720);
        new_window->setAttribute(Qt::WA_DeleteOnClose);
        new_window->show();
        qDebug() << "Opened new window '" << name << "'";
        return new_window;
    }

} // namespace mrover