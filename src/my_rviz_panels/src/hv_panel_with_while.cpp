
#include <my_rviz_panels/hv_panel.hpp>
#include <QVBoxLayout>
#include <QGridLayout>  
#include <QButtonGroup>  
#include <QPushButton>

#include <chrono>
using namespace std::chrono_literals;
#include <QString>
#include <QLabel>
#include <QTimer>
#include <thread>

#include <vector>

#include <QRadioButton>
#include <iostream>
#include <QPalette>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include "platoon_msgs/msg/lv_info.hpp"
#include <platoon_msgs/msg/lv_answer.hpp>
#include "platoon_msgs/msg/platoon_list.hpp"
#include "platoon_msgs/msg/user_inputs.hpp"



namespace my_rviz_panels
{
HVPanel::HVPanel(QWidget* parent) : Panel(parent)
{


    node = std::make_shared<rclcpp::Node>("hv_panel_node");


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

   this->publisher_user_inputs = node->create_publisher<platoon_msgs::msg::UserInputs>("/user_inputs", 100);
   this->subscription_platoon_list = node->create_subscription<platoon_msgs::msg::PlatoonList>(
        "/platoon_list", 1,
        std::bind(&HVPanel::platoonListCallback, this, std::placeholders::_1)
    );


    this->subscription_lv_answer = node->create_subscription<platoon_msgs::msg::LvAnswer>(
    "/lv_answer", 1,
    std::bind(&HVPanel::lvAnswerCallback, this, std::placeholders::_1)
);



}


void HVPanel::showFirstPage() {

     
//    this->lvBol = true;
   firstLayout = new QVBoxLayout;
   title = new QPushButton("Do you want to Platooning?", this);
   title->setEnabled(false);
   title->setObjectName("title");

   gridButton = new QGridLayout;
   gridButton->setHorizontalSpacing(10);  
   gridButton->setAlignment(Qt::AlignCenter);

   yes = new QPushButton("Yes");
   no = new QPushButton("No");
   yes->setObjectName("yes");
   no->setObjectName("no");


   firstLayout->addWidget(title);
   gridButton->addWidget(yes,0,0);
   gridButton->addWidget(no,0,1);
   firstLayout->addLayout(gridButton);
   mainlayout->addLayout(firstLayout);
   this->setStyleSheet(

      
       "QPushButton#title {"
        "   border-radius: 50px;"
       "   min-width: 80px;"
       "   background-color:rgb(95, 95, 95);"
       "   color: white;"
       "   font-size: 16px;"
       "   border: 2px solid #282C34 ;"
        " padding: 40px;"
    
       "}"    
       "QPushButton#yes, QPushButton#no {"
       "   padding: 30px;"
       "   background-color: rgb(12, 35, 82) ;" 
       "   color: white;"
       "    width: 50px;"
     
       "}"   

       "QPushButton#yes:hover, QPushButton#no:hover {"
       "   background-color: green;"  
       "}"
   );

   connect(yes, &QPushButton::clicked, this, &HVPanel::yesButton);
   connect(no, &QPushButton::clicked, this, &HVPanel::noButton);
}

void HVPanel::showSecondtPage() {

   secondLayout = new QVBoxLayout;
   platoonGroup = new QButtonGroup();


   loadingLabel = new QLabel("The Platoon List");
//    loadingLabel->setMinimumSize(30, 10);
   
   secondLayout->addWidget(loadingLabel);
   loadingLabel->setObjectName("platoonTitle");
   loadingLabel->setFixedHeight(20);
   secondLayout->addWidget(loadingLabel, 0, Qt::AlignTop);
   updatePlatoonUI();
   selectButton = new QPushButton("Select Platoon");
   secondLayout->addWidget(selectButton);
   selectButton->setObjectName("select");
   selectButton->setMinimumSize(150, 40);
   selectButton->setEnabled(true);
   mainlayout->addLayout(secondLayout);

   this->setStyleSheet(

       "QLabel#platoonTitle {"
       "   color: white;"
       "   font-size: 16px;"
       "   border-bottom: 2px solid #282C34 ;"
       " padding: 3px;"
          
       "}" 

       "QPushButton#select {"
       "   padding: 30px;"
       "   background-color:rgb(12, 35, 82) ;" 
       "   color: white;"
       "   font-size: 16px;"
       "}"  

        "QPushButton#select:hover{"
       "   background-color: green;"  
       "}" 

        "QRadioButton {"

       "   background-color:rgb(14, 13, 26);"
       "   color: white;"
       "   font-size: 16px;"
       "   border-bottom: 2px solid #282C34 ;"
        " padding: 30px;"
    
    
       "}" 

        "QRadioButton:hover, QRadioButton:checked{"
       "   background-color:rgb(61, 0, 0);"  
       "}"   
   );
   this->update();
   connect(selectButton, &QPushButton::clicked, this, &HVPanel::selectPlatoon);  
}

void HVPanel::showThirdPage() {


    thirdLayout = new QVBoxLayout;
    

    waitingLabel = new QLabel("Waiting for LV response...");
    waitingLabel->setAlignment(Qt::AlignCenter);
    waitingLabel->setStyleSheet("color: white; font-size: 18px; font-weight: bold;");
    thirdLayout->addWidget(waitingLabel);


    rejectButton = new QPushButton("Reject Initiation");
    rejectButton->setObjectName("reject");
    rejectButton->setMinimumSize(200, 50);
    rejectButton->setStyleSheet("background-color: rgb(12, 35, 82) ; color: white; font-size: 16px;");
    thirdLayout->addWidget(rejectButton, 0, Qt::AlignCenter);

    mainlayout->addLayout(thirdLayout);
    this->update();

    connect(rejectButton, &QPushButton::clicked, this, &HVPanel::rejectInitiation);
 


    if (rejectButton->isDown()){
    timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, &HVPanel::runWhileWaiting);
    timer->start(100);  
    }
    
}



void HVPanel::showForthPage() {

    std::cout << "We are in page 4" << std::endl;


    forthLayout = new QVBoxLayout;
    handoverLabel = new QLabel("Are You Ready to handover?");
    handoverLabel->setAlignment(Qt::AlignCenter);
    handoverLabel->setStyleSheet("color: white; font-size: 18px; font-weight: bold;");
    forthLayout->addWidget(handoverLabel);


   gridButton = new QGridLayout;
   gridButton->setHorizontalSpacing(10);  
   gridButton->setAlignment(Qt::AlignCenter);


   handoverYes = new QPushButton("Yes");
   handoverNo = new QPushButton("No");
   handoverYes->setObjectName("hyes");
   handoverNo->setObjectName("hno");

 


    gridButton->addWidget(handoverYes, 0,0);
    gridButton->addWidget(handoverNo, 0,1);
    forthLayout->addLayout(gridButton);
    mainlayout->addLayout(forthLayout);

  this->setStyleSheet(
  
       "QPushButton#hyes, QPushButton#hno {"
       "   padding: 30px;"
       "   background-color: rgb(12, 35, 82) ;" 
       "   color: white;"
       "    width: 50px;"
     
       "}"   

       "QPushButton#hyes:hover, QPushButton#hno:hover {"
       "   background-color: green;"  
       "}"
   );
    this->update();


    connect(handoverYes, &QPushButton::clicked, this, &HVPanel::handoverAccept);
    connect(handoverNo, &QPushButton::clicked, this, &HVPanel::handoverDeny);

    

}

void HVPanel::showFifthPage(){

    fifthLayout = new QVBoxLayout;
    joinLabel = new QLabel("You are joining the selected platoon");
    joinLabel->setAlignment(Qt::AlignCenter);
    joinLabel->setStyleSheet("color: white; font-size: 18px; font-weight: bold;");
    fifthLayout->addWidget(joinLabel);
    abortButton = new QPushButton("Abort Joinig");
    abortButton->setStyleSheet("background-color: rgb(12, 35, 82) ; color: white; font-size: 16px;");
    abortButton->setMinimumSize(200, 50);
    fifthLayout->addWidget(abortButton, 0, Qt::AlignCenter);
    mainlayout->addLayout(fifthLayout);
    connect(abortButton, &QPushButton::clicked, this, &HVPanel::abortJoinig);

}
void HVPanel::abortJoinig(){
   
    this->counter = 0;
    while(this->counter<=this->limit)
    {
      user_inputs.request_list = false;
        user_inputs.reject_initiation = false;
        user_inputs.confirm_handover = false;
        user_inputs.abort_joining = true;
        user_inputs.confirm_takeover = false;
        user_inputs.initiate_leaving = false;
        publisher_user_inputs->publish(user_inputs);  
        this->counter++;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));



    }
   
//     publish_timer_ = node->create_wall_timer(
//       100ms,
//       [this]() {
//         if (this->counter>= this->limit) {
//           publish_timer_->cancel();
//           publish_timer_.reset();
//         user_inputs.request_list = false;
//         user_inputs.reject_initiation = false;
//         user_inputs.confirm_handover = false;
//         user_inputs.abort_joining = true;
//         user_inputs.confirm_takeover = false;
//         user_inputs.initiate_leaving = false;
//           publisher_user_inputs->publish(user_inputs);
//           return;
//         }
//         user_inputs.abort_joining = true;
    
//         publisher_user_inputs->publish(user_inputs);
//         this->counter++;
//       }
//   );
   
   
    // QTimer*  publishTimer = new QTimer(this);
    //  connect(publishTimer, &QTimer::timeout, this, [this, publishTimer]() {
    //     if (this->counter >= limit) {
    //         publishTimer->stop();
    //         publishTimer->deleteLater();
    //         return;
    //     }
    //     user_inputs.request_list = false;
    //     user_inputs.reject_initiation = false;
    //     user_inputs.confirm_handover = false;
    //     user_inputs.abort_joining = true;
    //     user_inputs.confirm_takeover = false;
    //     user_inputs.initiate_leaving = false;

    //     publisher_user_inputs->publish(user_inputs);
    //     this->counter++;
    //         });
    // publishTimer->start(10);  // Publish every 10ms
    this->page = 1;
    updateUI();
}
void HVPanel::handoverAccept(){
    this->counter = 0;
      while(this->counter<=this->limit)
    {
      user_inputs.request_list = false;
        user_inputs.reject_initiation = false;
        user_inputs.confirm_handover = true;
        user_inputs.abort_joining = false;
        user_inputs.confirm_takeover = false;
        user_inputs.initiate_leaving = false;
        publisher_user_inputs->publish(user_inputs);  
        this->counter++;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        

    }
   
//         publish_timer_ = node->create_wall_timer(
//       100ms,
//       [this]() {
//         if (this->counter>= this->limit) {
//           publish_timer_->cancel();
//           publish_timer_.reset();
//         user_inputs.request_list = false;
//         user_inputs.reject_initiation = false;
//         user_inputs.confirm_handover = true;
//         user_inputs.abort_joining = false;
//         user_inputs.confirm_takeover = false;
//         user_inputs.initiate_leaving = false;
//           publisher_user_inputs->publish(user_inputs);
//           return;
//         }
//         user_inputs.confirm_handover = true;
    
//         publisher_user_inputs->publish(user_inputs);
//         this->counter++;
//       }
//   );
    // QTimer* publishTimer = new QTimer(this);
    // connect(publishTimer, &QTimer::timeout, this, [this, publishTimer]() {
    //     if (this->counter >= limit) {
    //         publishTimer->stop();
    //         publishTimer->deleteLater();
    //         return;
    //     }
    //     user_inputs.request_list = false;
    //     user_inputs.reject_initiation = false;
    //     user_inputs.confirm_handover = true;
    //     user_inputs.abort_joining = false;
    //     user_inputs.confirm_takeover = false;
    //     user_inputs.initiate_leaving = false;

    //     publisher_user_inputs->publish(user_inputs);
    //     this->counter++;

    // });
    // publishTimer->start(10);  // Publish every 10ms

    
    this->page = 5;
    updateUI();

                    
}
void HVPanel::handoverDeny(){
    this->counter = 0;
          while(this->counter<=this->limit)
    {
       user_inputs.request_list = false;
        user_inputs.reject_initiation = false;
        user_inputs.confirm_handover = false;
        user_inputs.abort_joining = false;
        user_inputs.confirm_takeover = false;
        user_inputs.initiate_leaving = false;
        publisher_user_inputs->publish(user_inputs);  
        this->counter++;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));



    }
//     publish_timer_ = node->create_wall_timer(
//       100ms,
//       [this]() {
//         if (this->counter>= this->limit) {
//           publish_timer_->cancel();
//           publish_timer_.reset();
//         user_inputs.request_list = false;
//         user_inputs.reject_initiation = false;
//         user_inputs.confirm_handover = false;
//         user_inputs.abort_joining = false;
//         user_inputs.confirm_takeover = false;
//         user_inputs.initiate_leaving = false;
//           publisher_user_inputs->publish(user_inputs);
//           return;
//         }
    
//         publisher_user_inputs->publish(user_inputs);
//         this->counter++;
//       }
//   );
    // QTimer*  publishTimer = new QTimer(this);

    // connect(publishTimer, &QTimer::timeout, this, [this, publishTimer]() {
    //     if (this->counter >= limit) {
    //         publishTimer->stop();
    //         publishTimer->deleteLater();
    //         return;
    //     }
    //     user_inputs.request_list = false;
    //     user_inputs.reject_initiation = false;
    //     user_inputs.confirm_handover = false;
    //     user_inputs.abort_joining = false;
    //     user_inputs.confirm_takeover = false;
    //     user_inputs.initiate_leaving = false;

    //     publisher_user_inputs->publish(user_inputs);
    //     this->counter++;

    // });
    // publishTimer->start(10);  // Publish every 10ms
    this->page = 1;
    updateUI();
}


void HVPanel::rejectInitiation() {
    std::cout << "User rejected initiation!" << std::endl;
    this->counter = 0;
    while(this->counter<=this->limit)
    {
      user_inputs.request_list = false;
        user_inputs.reject_initiation = true;
        user_inputs.confirm_handover = false;
        user_inputs.abort_joining = false;
        user_inputs.confirm_takeover = false;
        user_inputs.initiate_leaving = false;
        publisher_user_inputs->publish(user_inputs);  
        this->counter++;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

    }
//      publish_timer_ = node->create_wall_timer(
//       100ms,
//       [this]() {
//         if (this->counter>= this->limit) {
//           publish_timer_->cancel();
//           publish_timer_.reset();
//         user_inputs.request_list = false;
//         user_inputs.reject_initiation = true;
//         user_inputs.confirm_handover = false;
//         user_inputs.abort_joining = false;
//         user_inputs.confirm_takeover = false;
//         user_inputs.initiate_leaving = false;
//           publisher_user_inputs->publish(user_inputs);
//           return;
//         }
//         user_inputs.reject_initiation = true;
    
//         publisher_user_inputs->publish(user_inputs);
//         this->counter++;
//       }
//   );
    // QTimer*  publishTimer = new QTimer(this);

    // connect(publishTimer, &QTimer::timeout, this, [this, publishTimer]() {
    //     if (this->counter >= limit) {
    //         publishTimer->stop();
    //         publishTimer->deleteLater();
    //         return;
    //     }
    //     user_inputs.request_list = false;
    //     user_inputs.reject_initiation = true;
    //     user_inputs.confirm_handover = false;
    //     user_inputs.abort_joining = false;
    //     user_inputs.confirm_takeover = false;
    //     user_inputs.initiate_leaving = false;

    //     publisher_user_inputs->publish(user_inputs);
    //     this->counter++;

    // });
    // publishTimer->start(10);  // Publish every 10ms



    this->page = 1;

    updateUI();
}
//   void setMsgValue(bool request,bool init, bool handover, bool abort, bool confirm, bool leav)
// {
// user_inputs.request_list = request;
//         user_inputs.reject_initiation = init;
//         user_inputs.confirm_handover = handover;
//         user_inputs.abort_joining = abort;
//         user_inputs.confirm_takeover = confirm;
//         user_inputs.initiate_leaving = leav;
//         publisher_user_inputs->publish(user_inputs);

// }

void HVPanel::runWhileWaiting() {
    if (!rejectButton->isDown()) {  
        if (this->lvanswerBol[0]) {
        // std::cout << "In accept Mode" << std::endl;
        // waitingLabel->setText("LV has accepted!\nYou are directing to the next page...");
        // waitingLabel->setStyleSheet("color: green; font-size: 18px;");
        // rejectButton->hide();
        // sleep(3);
        this->page= 4;
        updateUI();
    } 
    else if (this->lvanswerBol[1]) {

        // waitingLabel->setText("LV has denied!\nYou are directing to the next page...");
        // waitingLabel->setStyleSheet("color: red; font-size: 18px;");
        // rejectButton->hide();
        // sleep(3);
        this->page=1;
        updateUI();

      
    }
       
    }
}


void HVPanel::lvAnswerCallback(const platoon_msgs::msg::LvAnswer::SharedPtr msg) 
{
    LVAnswer lvanswer;
    if (msg->accept && this->lvBol) {
        std::cout << "LV Accepted!" << std::endl;
        lvanswer.accept = msg->accept;
        lvanswerBol[0] = lvanswer.accept;
        this->lvBol = false;

        // Ensure UI updates happen in the main thread
        QMetaObject::invokeMethod(this, [this]() {
            runWhileWaiting();
        }, Qt::QueuedConnection);
        
    } else if (msg->deny && this->lvBol) {
        std::cout << "LV Denied!" << std::endl;
        lvanswer.accept = msg->deny;
        lvanswerBol[1] = lvanswer.accept;
        this->lvBol = false;

        QMetaObject::invokeMethod(this, [this]() {
            runWhileWaiting();
        }, Qt::QueuedConnection);
    }
}

void HVPanel::selectPlatoon(){
    std::cout << "The Platton is selected!" << std::endl; 

    QAbstractButton* selectedButton = platoonGroup->checkedButton();
    std::cout << "PlatoonGroup contains: " << platoonGroup->buttons().size() << " buttons." << std::endl;

    if (selectedButton) {
        QString selectedLvId = selectedButton->property("lv_id").toString();
        std::cout << "Selected LV ID: " << selectedLvId.toStdString() << std::endl;

        auto user_input_msg = platoon_msgs::msg::UserInputs();
        user_input_msg.selected_lv_id = selectedLvId.toInt(); 
        publisher_user_inputs->publish(user_input_msg);
        this->page=3;
        updateUI();
    } else {
        std::cout << "No platoon selected!" << std::endl;
    }


}

void HVPanel::clearLayout(QLayout* layout) {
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

void HVPanel::clearMainLayout() {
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




void HVPanel::updateUI() {
   std::cout << "page Number:"<<this->page<< std::endl; 
    clearMainLayout(); 

    if (page == 1) {
        showFirstPage();
    } else if (page == 2) {
        showSecondtPage();
    }
    else if(page==3){
        showThirdPage();
    }
    else if(page==4){
        showForthPage();
    }
    else if(page==5){
        showFifthPage();

    }
}


HVPanel::~HVPanel() = default;
void HVPanel::yesButton(){

   std::cout << "Yes BUtton clicked!" << std::endl; 
   //user_inputs.request_list = true;
   //publisher_user_inputs->publish(user_inputs);
   while(this->counter<=this->limit)
    {
        user_inputs.request_list = true;
        user_inputs.reject_initiation = false;
        user_inputs.confirm_handover = false;
        user_inputs.abort_joining = false;
        user_inputs.confirm_takeover = false;
        user_inputs.initiate_leaving = false;

        publisher_user_inputs->publish(user_inputs);  
        this->counter++;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

    }

  

//      publish_timer_ = node->create_wall_timer(
//       100ms,
//       [this]() {
//         if (this->counter>= this->limit) {
//           publish_timer_->cancel();
//           publish_timer_.reset();
//         user_inputs.request_list = true;
//         user_inputs.reject_initiation = false;
//         user_inputs.confirm_handover = false;
//         user_inputs.abort_joining = false;
//         user_inputs.confirm_takeover = false;
//         user_inputs.initiate_leaving = false;
//           publisher_user_inputs->publish(user_inputs);
//           return;
//         }
//         user_inputs.request_list = true;
    
//         publisher_user_inputs->publish(user_inputs);
//         this->counter++;
//       }
//   );


   this->page=2;
   updateUI();


   }

void HVPanel::noButton(){

   std::cout << "No BUtton clicked!" << std::endl; 
}

void HVPanel::platoonListCallback(const platoon_msgs::msg::PlatoonList::SharedPtr msg) {
    // std::cout << "Received platoon list message!" << std::endl;

    this->storedPlatoons.clear();

    for (size_t i = 0; i < msg->lv_id.size(); i++) {
        PlatoonData platoon;
        platoon.lv_id = msg->lv_id[i];
        platoon.numberplate = msg->numberplate[i];
        platoon.destination = msg->destination[i];
        platoon.eta = msg->eta[i];
        platoon.distance = msg->distance_to_destination[i];

        this->storedPlatoons.push_back(platoon);

    }

    // Debug output to verify data storage
    // std::cout << "Stored Platoon Data:" << std::endl;
    // for (const auto& p : storedPlatoons) {
    //     std::cout << "LV ID=" << p.lv_id
    //               << ", Numberplate=" << p.numberplate
    //               << ", Destination=" << p.destination
    //               << ", ETA=" << p.eta << " min"
    //               << ", Distance=" << p.distance << " km" << std::endl;
    // }

    // Update the UI with the stored data
    // updatePlatoonUI();
}




 void HVPanel::updatePlatoonUI() {

    platoonLayout = new QVBoxLayout();
    platoonLayout->setObjectName("platoonLayout");
      platoonGroup = new QButtonGroup(this);


    for (size_t i = 0; i < storedPlatoons.size(); ++i) {
        QString buttonText = QString("LV ID: %1 | Plate: %2 | Dest: %3 | ETA: %4min | Dist: %5km")
                                 .arg(storedPlatoons[i].lv_id)
                                 .arg(QString::fromStdString(storedPlatoons[i].numberplate))
                                 .arg(QString::fromStdString(storedPlatoons[i].destination))
                                 .arg(storedPlatoons[i].eta)
                                 .arg(storedPlatoons[i].distance, 0, 'f', 1);

        QRadioButton* platoonButton = new QRadioButton(buttonText);
        platoonButton->setObjectName("platoon");
        platoonButton->setMinimumSize(300, 50);  
        platoonButton->setProperty("lv_id", QString::number(storedPlatoons[i].lv_id));
        platoonGroup->addButton(platoonButton);  
        platoonLayout->addWidget(platoonButton);
     
    }

    secondLayout->addLayout(platoonLayout);
   

       this->update();
       
}

}

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(my_rviz_panels::HVPanel, rviz_common::Panel)

