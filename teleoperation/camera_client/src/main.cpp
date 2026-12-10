#include "pch.hpp"

#include "CameraClientMainWindow.hpp"
#include "CameraClientNode.hpp"
#include "CameraConfigWidget.hpp"

#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QMessageBox>
#include <QTextStream>
#include <cmath>
#include <mrover/msg/fix_status.hpp>
#include <mutex>
#include <optional>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <vector>

auto main(int argc, char** argv) -> int {
    QApplication app(argc, argv);

    gst_init(nullptr, nullptr);

    rclcpp::init(argc, argv);

    auto node = std::make_shared<mrover::CameraClientNode>();

    auto mainWindow = std::make_shared<mrover::CameraClientMainWindow>();
    auto secondWindow = std::make_shared<mrover::CameraClientMainWindow>();

    mainWindow->setWindowTitle("MRover Cameras");
    mainWindow->setMinimumSize(1280, 720);

    auto* siteToolbar = mainWindow->addToolBar("Site");
    auto* attributeSiteAction = siteToolbar->addAction("Attribute site");
    auto* exportSiteTagsAction = siteToolbar->addAction("Export Site Data");

    auto* siteToolbarSide = secondWindow->addToolBar("Site");
    auto* attributeSiteActionSide = siteToolbarSide->addAction("Attribute site");
    auto* exportSiteTagsActionSide = siteToolbarSide->addAction("Export Site Data");

    QObject::connect(mainWindow.get(),
                     &mrover::CameraClientMainWindow::cameraConfigChanged,
                     mainWindow.get(),
                     [siteToolbar](std::string const& config) {
                         siteToolbar->setVisible(config == "science");
                     });

    QObject::connect(secondWindow.get(),
                     &mrover::CameraClientMainWindow::cameraConfigChanged,
                     secondWindow.get(),
                     [siteToolbarSide](std::string const& config) {
                         siteToolbarSide->setVisible(config == "science");
                     });

    struct SiteTag {
        QString name;
        double latitude;
        double longitude;
    };

    std::vector<SiteTag> tags;

    secondWindow->setWindowTitle("Second MRover Cameras");
    secondWindow->setMinimumSize(1280, 720);

    std::mutex gpsMutex;
    std::optional<sensor_msgs::msg::NavSatFix> latestGps;
    std::optional<mrover::msg::FixStatus> latestGpsStatus;

    auto gpsSubscription = node->create_subscription<sensor_msgs::msg::NavSatFix>(
            "/gps/fix", 10, [&](sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
                std::lock_guard lock(gpsMutex);
                latestGps = *msg;
            });

    auto gpsStatusSubscription = node->create_subscription<mrover::msg::FixStatus>(
            "/gps_fix_status", 10, [&](mrover::msg::FixStatus::ConstSharedPtr msg) {
                std::lock_guard lock(gpsMutex);
                latestGpsStatus = *msg;
            });


    auto openSiteDialog = [&tags, &gpsMutex, &latestGps, &latestGpsStatus](QWidget* parent) {
        QDialog dialog(parent);
        dialog.setWindowTitle("Attribute Site");

        auto* site = new QLineEdit(&dialog);
        site->setText("<no site>");

        auto* latitude = new QDoubleSpinBox(&dialog);
        latitude->setRange(-90.0, 90.0);
        latitude->setDecimals(7);

        auto* longitude = new QDoubleSpinBox(&dialog);
        longitude->setRange(-180.0, 180.0);
        longitude->setDecimals(7);

        auto* form = new QFormLayout;
        form->addRow("Site", site);
        form->addRow("Latitude", latitude);
        form->addRow("Longitude", longitude);

        std::optional<sensor_msgs::msg::NavSatFix> gps;
        std::optional<mrover::msg::FixStatus> gpsStatus;

        {
            std::lock_guard lock(gpsMutex);
            gps = latestGps;
            gpsStatus = latestGpsStatus;
        }

        if (gps && gpsStatus &&
            gpsStatus->fix_type.fix != mrover::msg::FixType::NO_SOL) {
            latitude->setValue(gps->latitude);
            longitude->setValue(gps->longitude);
        }

        else {
            qWarning() << "No valid GPS fix received; enter coordinates manually.";
        }

        auto* buttons = new QDialogButtonBox(
                QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);

        QObject::connect(buttons, &QDialogButtonBox::accepted,
                         &dialog, [&dialog, &tags, site, latitude, longitude]() {
                             QString const name = site->text().trimmed();

                             bool const duplicate = std::any_of(
                                     tags.begin(), tags.end(),
                                     [&name](SiteTag const& tag) {
                                         return tag.name.trimmed().compare(name, Qt::CaseInsensitive) == 0;
                                     });

                             auto const roundedCoordinate = [](double coordinate) {
                                 return std::llround(coordinate * 10'000'000.0);
                             };
                             bool const duplicateCoordinates = std::any_of(
                                     tags.begin(), tags.end(),
                                     [&latitude, &longitude, &roundedCoordinate](SiteTag const& tag) {
                                         return roundedCoordinate(tag.latitude) == roundedCoordinate(latitude->value()) &&
                                                roundedCoordinate(tag.longitude) == roundedCoordinate(longitude->value());
                                     });

                             bool const isDefaultName =
                                     name.compare("<no site>", Qt::CaseInsensitive) == 0;

                             if (name.isEmpty() || isDefaultName || duplicate || duplicateCoordinates) {
                                 QString message;
                                 if (name.isEmpty() || isDefaultName) {
                                     message = "Enter a site name other than <no site>.";
                                 }

                                 else if (duplicate) {
                                     message = "A tag with this name already exists.";
                                 }

                                 else {
                                     message = "A tag with these coordinates already exists.";
                                 }

                                 QMessageBox::warning(
                                         &dialog,
                                         "Invalid site tag",
                                         message);
                                 return;
                             }

                             dialog.accept();
                         });

        QObject::connect(buttons, &QDialogButtonBox::rejected,
                         &dialog, &QDialog::reject);


        auto* layout = new QVBoxLayout(&dialog);
        layout->addLayout(form);
        layout->addWidget(buttons);

        if (dialog.exec() == QDialog::Accepted) {
            tags.push_back(SiteTag{
                    site->text().trimmed(),
                    latitude->value(),
                    longitude->value()});
        }
    };

    auto writeDataToFile = [&tags](QWidget* parent) {
        QString filePath = QFileDialog::getSaveFileName(
                parent,
                "Export Site Data",
                QDir::homePath() + "/site_tags.csv",
                "CSV files (*.csv)");

        if (filePath.isEmpty()) {
            return; // User cancelled the dialog
        }

        QFile file(filePath);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            qWarning() << "Could not write site tags:" << file.errorString();
            return;
        }

        QTextStream out(&file);
        out << "site,latitude,longitude\n";

        for (auto const& tag: tags) {
            QString escapedName = tag.name;
            escapedName.replace("\"", "\"\"");

            out << "\"" << escapedName << "\","
                << tag.latitude << ","
                << tag.longitude << "\n";
        }
    };

    QObject::connect(exportSiteTagsAction, &QAction::triggered,
                     mainWindow.get(), [writeDataToFile, parent = mainWindow.get()] {
                         writeDataToFile(parent);
                     });

    QObject::connect(exportSiteTagsActionSide, &QAction::triggered,
                     secondWindow.get(), [writeDataToFile, parent = secondWindow.get()] {
                         writeDataToFile(parent);
                     });

    QObject::connect(attributeSiteAction, &QAction::triggered,
                     mainWindow.get(),
                     [openSiteDialog, parent = mainWindow.get()] {
                         openSiteDialog(parent);
                     });

    QObject::connect(attributeSiteActionSide, &QAction::triggered,
                     secondWindow.get(),
                     [openSiteDialog, parent = secondWindow.get()] {
                         openSiteDialog(parent);
                     });


    QObject::connect(node.get(), &mrover::CameraClientNode::cameraDiscovered,
                     mainWindow.get(), [mainWindow, secondWindow, node](mrover::CameraInfo const& info) {
                         std::string const& name = info.name;

                         mrover::CameraCallbacks callbacks{
                                 .onHide = [mainWindow, secondWindow, name]() {
                                     auto fun = [name](std::shared_ptr<mrover::CameraClientMainWindow> const& window) {
                                         window->getCameraGridWidget()->hideVideo(name);
                                         if (auto* widget = window->getCameraGridWidget()->getGstVideoWidget(name)) {
                                             widget->stop();
                                         }
                                     };
                                     
                                     if(name.ends_with("_main")){
                                         fun(mainWindow);
                                     }else if(name.ends_with("_second")){
                                         fun(secondWindow);
                                     }
                                     return true; },
                                 .onShow = [mainWindow, secondWindow, name]() {
                                     auto fun = [name](std::shared_ptr<mrover::CameraClientMainWindow> const& window) {
                                         window->getCameraGridWidget()->showVideo(name);
                                         if (auto* widget = window->getCameraGridWidget()->getGstVideoWidget(name)) {
                                             widget->play();
                                         }
                                     };
                                     
                                     if(name.ends_with("_main")){
                                         fun(mainWindow);
                                     }else if(name.ends_with("_second")){
                                         fun(secondWindow);
                                     }
                                     return true; },
                                 .onPause = [node, name]() { return node->requestPause(name); },
                                 .onPlay = [node, name]() { return node->requestPlay(name); },
                                 .onStop = [node, name]() { return node->requestStop(name); },
                                 .onScreenshot = [node, name]() { return node->requestScreenshot(name); },
                                 .onResize = [mainWindow, secondWindow, name](int w, int h) {
                                     auto fun = [name, w, h](std::shared_ptr<mrover::CameraClientMainWindow> const& window) {
                                         window->getCameraGridWidget()->resizeCamera(name, w, h); 
                                     };

                                     if(name.ends_with("_main")){
                                         fun(mainWindow);
                                     }else if(name.ends_with("_second")){
                                         fun(secondWindow);
                                     } },
                                 .onRotate = [mainWindow, secondWindow, name]() {
                                     auto fun = [name](std::shared_ptr<mrover::CameraClientMainWindow> const& window) {
                                         window->getCameraGridWidget()->rotateCamera(name); 
                                     };

                                     if(name.ends_with("_main")){
                                         fun(mainWindow);
                                     }else if(name.ends_with("_second")){
                                         fun(secondWindow);
                                     } }};

                         if (name.ends_with("_main")) {
                             mainWindow->createCamera(name, info.pipeline, std::move(callbacks));
                         } else if (name.ends_with("_second")) {
                             secondWindow->createCamera(name, info.pipeline, std::move(callbacks));
                         }
                     });

    QObject::connect(node.get(), &mrover::CameraClientNode::imageCaptured,
                     mainWindow.get(), &mrover::CameraClientMainWindow::showImagePreview);
    // not sure how to integrate this into the secondary window

    auto configs = node->loadCameraConfigs();

    mainWindow->setConfigs(std::move(configs));
    secondWindow->setConfigs(std::move(configs));

    QObject::connect(mainWindow.get(), &mrover::CameraClientMainWindow::closed, []() {
        rclcpp::shutdown();
    });

    rclcpp::executors::MultiThreadedExecutor exec;
    exec.add_node(node);

    QTimer spinTimer;
    QObject::connect(&spinTimer, &QTimer::timeout, [&exec]() {
        if (rclcpp::ok()) {
            exec.spin_some();
        }
    });
    spinTimer.start(10); // 10ms

    mainWindow->show();
    secondWindow->show();

    int const result = QApplication::exec();

    exec.remove_node(node);

    return result;
}
