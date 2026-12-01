#pragma once

#include "CameraClientMainWindow.hpp"
#include <qboxlayout.h>
#include <qdialog.h>
#include <qglobal.h>
#include <qpushbutton.h>
#include <qtmetamacros.h>
#include <qwidget.h>

namespace mrover {
    class MoveToWindowButton : public QPushButton {
        Q_OBJECT

        public:
            explicit MoveToWindowButton(
                const QString& title, 
                const std::string& cameraName, 
                const std::string& pipeline, 
                QWidget* parent = nullptr
            ): QPushButton(title, parent){
                connect(this, &QPushButton::pressed, this, [this, cameraName, pipeline]() {
                    MoveToWindowButton::createRequested(cameraName, pipeline);
                });
            }

            void sendCreateRequest(std::string name, std::string pipeline){
                qDebug() << "Sending create request";
                emit createRequested(std::move(name), std::move(pipeline));
            }
        
        private:

        signals:
            void createRequested(std::string name, std::string pipeline);
    };
    class MoveCameraPopup : public QDialog {
        Q_OBJECT

        QWidget* widget;
        QVBoxLayout* layout;
        std::vector<MoveToWindowButton*> move_buttons;
        QFrame * line;
        QLineEdit* new_window_text_edit;
        MoveToWindowButton* new_window_button;
        
        QLabel* nameLabel;
        
    
    public:
        explicit MoveCameraPopup(std::string const& cameraName, std::string const& pipeline, QWidget* parent = nullptr);
        static auto createNewWindow(QString const& name) -> CameraClientMainWindow*;

    signals:
        void createRequested(std::string name, std::string pipeline);

        // Used to tell VideoSelectorWidget to delete old camera
        void pressed(std::string name);
    
    private:
        std::vector<CameraClientMainWindow*> mainWindows;
    
    private slots:

        // Forwards the pressed signal
        void sendPressed(std::string name);
        
    };    
} // namespace mrover