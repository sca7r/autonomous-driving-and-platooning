#include <my_rviz_panels/lv_panel.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <QPalette>
#include <QVBoxLayout>
#include <QGridLayout>  
#include <QPushButton>
#include <QLabel>
#include <QTimer>
#include <mutex>
#include "geometry_msgs/msg/pose.hpp"
#include "platoon_msgs/msg/lv_info.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "platoon_msgs/msg/hv_info.hpp"




namespace my_rviz_panels {


LVPanel::LVPanel(QWidget* parent) : rviz_common::Panel(parent) {
  node = std::make_shared<rclcpp::Node>("lv_panel_node");


    executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node);

  
    spin_thread = std::thread([this]() {
        this->executor->spin();  
    });

   setFixedSize(400,500);
   QPalette pal = palette();
   pal.setColor(QPalette::Window, QColor("#2E2E2E"));  
   this->setPalette(pal);
   this->setAutoFillBackground(true);
   mainlayout = new QVBoxLayout;

   std::cout << "Page Number:"<<this->page << std::endl; 
   updateUI();
   setLayout(mainlayout);
   this->update();

   publisher_lv_info = node->create_publisher<platoon_msgs::msg::LvInfo>("/response_lv_panel", 1);
   
   subscription_lv_info = node->create_subscription<platoon_msgs::msg::LvInfo>(
        "/response_lv", 1,
        std::bind(&LVPanel::lvInfoCallback, this, std::placeholders::_1)
    );

this->subscription_request = node->create_subscription<platoon_msgs::msg::HvInfo>(
    "/request_to_lv", 1,
    std::bind(&LVPanel::requestCallback, this, std::placeholders::_1));

connect(this, &LVPanel::requestReceived, this, [this](int id) {
        this->request_id = id;
        updateUI();  
    });


timer_pub = new QTimer(this);
connect(timer_pub, &QTimer::timeout, this, &LVPanel::publishLvInfo);
timer_pub->start(1000); 




}
LVPanel::~LVPanel() = default;
void LVPanel::showFirstPage(){
 this->checkcall=true;
 firstLayout = new QVBoxLayout;
 requestLabel = new QLabel("Waiting for HV request...");
 requestLabel->setAlignment(Qt::AlignCenter);
 requestLabel->setStyleSheet("color: white; font-size: 18px; font-weight: bold;border: 2px solid #282C34;padding: 3px;");
 firstLayout->addWidget(requestLabel);
 mainlayout->addLayout(firstLayout);
timer = new QTimer(this);
connect(timer, &QTimer::timeout, this, &LVPanel::runWhileWaiting);
timer->start(100); 

}

void LVPanel::showSecondPage() {
    secondLayout = new QVBoxLayout;

    // Display LV request label

    // Retrieve HV data if available
    if (hvMap.find(request_id) != hvMap.end()) {
   

        const auto& hv = hvMap[request_id];
         leadVehicleLabel = new QLabel(QString("Lead Vehicle ID: %1").arg(hv.lv_id));
    leadVehicleLabel->setAlignment(Qt::AlignCenter);
    leadVehicleLabel->setStyleSheet("color: rgb(146, 0, 0); font-size: 18px; font-weight: bold; background:rgb(252, 141, 141); padding: 3px;");
    secondLayout->addWidget(leadVehicleLabel);

        QString hvInfoText = QString(
            "HV ID: %1\n"
            "LV ID: %2\n"
            "Plate: %3\n"
            "Destination: %4\n"
            "ETA: %5\n"
            "Distance: %6 km\n"
            "Model: %7\n"
            "Colour: %8"
        ).arg(hv.hv_id)
         .arg(hv.lv_id)
         .arg(QString::fromStdString(hv.numberplate))
         .arg(QString::fromStdString(hv.destination))
         .arg(QString::fromStdString(hv.eta))
         .arg(QString::fromStdString(hv.distance))
         .arg(QString::fromStdString(hv.car_model))
         .arg(QString::fromStdString(hv.colour));

        QLabel* hvInfoLabel = new QLabel(hvInfoText);
        hvInfoLabel->setAlignment(Qt::AlignCenter);
        hvInfoLabel->setStyleSheet("color: white; font-size: 16px; font-weight: bold; background:rgb(50, 50, 50); padding: 5px;");
        secondLayout->addWidget(hvInfoLabel);
    } else {
        QLabel* hvInfoLabel = new QLabel("No HV Info Available");
        hvInfoLabel->setAlignment(Qt::AlignCenter);
        hvInfoLabel->setStyleSheet("color: white; font-size: 16px; font-weight: bold;");
        secondLayout->addWidget(hvInfoLabel);
    }

    // Question label
    questionLabel = new QLabel("A vehicle is requesting to join.\nDo you accept?");
    questionLabel->setAlignment(Qt::AlignCenter);
    questionLabel->setStyleSheet("color: white; font-size: 18px; font-weight: bold; border: 2px solid #282C34; padding: 3px;");
    secondLayout->addWidget(questionLabel);

    // Buttons
    gridButton = new QGridLayout;
    joinYes = new QPushButton("Yes");
    joinNo = new QPushButton("No");

    gridButton->addWidget(joinYes, 0, 0);
    gridButton->addWidget(joinNo, 0, 1);
    secondLayout->addLayout(gridButton);

    // Button styling
    this->setStyleSheet(
        "QPushButton {"
        "   padding: 15px;"
        "   background-color: rgb(146, 0, 0);"
        "   color: white;"
        "}"
        "QPushButton:hover {"
        "   background-color: green;"
        "}"
    );

    // Connect buttons to functions
    connect(joinYes, &QPushButton::clicked, this, &LVPanel::joinAccept);
    connect(joinNo, &QPushButton::clicked, this, &LVPanel::joinDeny);

    mainlayout->addLayout(secondLayout);
}


void LVPanel::showThirdPage(){
thirdLayout = new QVBoxLayout;
confirmLabel = new QLabel("The HV is free to join");
confirmLabel->setAlignment(Qt::AlignCenter);
confirmLabel->setStyleSheet("color: white; font-size: 18px; font-weight: bold;border: 2px solid #282C34; padding: 3px;");
thirdLayout->addWidget(confirmLabel); 
mainlayout->addLayout(thirdLayout);

}
void LVPanel::joinAccept() {
    std::cout << "Accept"<< std::endl; 

    this->lv_info.answer.accept=true;
    this->lv_info.answer.deny=false;
    this->page= 3;
    publishLvInfo();
    updateUI();


}
void LVPanel::joinDeny() {
    std::cout << "Deny"<< std::endl; 

    this->lv_info.answer.deny=true;
    this->lv_info.answer.accept=false;
    this->page= 1;
    publishLvInfo();
    updateUI();


}

void LVPanel::publishLvInfo() {
    std::lock_guard<std::mutex> lock(lv_info_mutex);
    if (publisher_lv_info) {
        publisher_lv_info->publish(this->lv_info);
        // std::cout << "Publishing LV Info continuously..." << std::endl;
    }
}



void LVPanel::runWhileWaiting() {
  
    if (this->request_id!=0 && this->onetime) {
        
        this->page= 2;
        this->onetime=false;
        updateUI();
    } 
       
    
}


void LVPanel::updateUI(){
   std::cout << "page Number:"<<this->page<< std::endl; 
   clearMainLayout(); 

   if(this->page==1){
    showFirstPage();
   }
   else if(this->page==2){
    showSecondPage();
   }
   else if(this->page==3){
    showThirdPage();
   }
  
   

}
void LVPanel::lvInfoCallback(const platoon_msgs::msg::LvInfo::SharedPtr msg)
{

if(msg){
    this->lv_info = *msg;

}
}



void LVPanel::requestCallback(const platoon_msgs::msg::HvInfo::SharedPtr msg)
{
    if (msg && this->onetime) {
        this->request_id = msg->hv_id;  
        hvMap[msg->hv_id] = *msg;       

        std::cout << "Received HV request from ID: " << msg->hv_id << std::endl;
        emit requestReceived(msg->hv_id);  
}
}

void LVPanel::clearLayout(QLayout* layout) {
    if (!layout) return;  
    while (QLayoutItem* item = layout->takeAt(0)) {
        if (QWidget* widget = item->widget()) {
            widget->hide();
            widget->deleteLater();  
        } 
        else if (QLayout* childLayout = item->layout()) {
            clearLayout(childLayout);  
            childLayout->deleteLater(); 
        }
        delete item;  
    }
}

void LVPanel::clearMainLayout() {
    if (!this->mainlayout) return;  

    while (QLayoutItem* item = this->mainlayout->takeAt(0)) { 
        if (QWidget* widget = item->widget()) {
            widget->hide();
            widget->deleteLater();  
        } 
        else if (QLayout* layout = item->layout()) {
            clearLayout(layout);  
            layout->deleteLater();  
        }
        delete item;
    }

    this->mainlayout->update();  
}

} 


PLUGINLIB_EXPORT_CLASS(my_rviz_panels::LVPanel, rviz_common::Panel)
