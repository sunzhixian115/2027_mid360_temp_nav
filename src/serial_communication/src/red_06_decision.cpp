#include "red.h"

void RefereeSystemNode::decisionTick()
{
  //publishGoal(point);
}

void RefereeSystemNode::homeCruise()//基地区前哨站巡航
{
  int choice = ( (420 - second_ ) / 30)%2;
  
  if(choice == 1)
  {
    publishGoal(attack_point_1_);
  }
  else
  {
    publishGoal(attack_point_2_);
  }

  return;
}

void RefereeSystemNode::no_out_poset_Cruise()//前哨站巡航
{
  int choice = ( (420 - second_ ) / 30)%2;
  
  if(choice == 1)
  {
    publishGoal(no_outpost_point_1_);
  }
  else
  {
    publishGoal(no_outpost_point_2_);
  }

  return;
}

void RefereeSystemNode::highCruise()//高地巡航
{
  int choice = ( (420 - second_ ) / 30)%3;
  if(choice == 1)
  {
    publishGoal(high_point_1_);
  }
  else if(choice == 2)
  {
    publishGoal(high_point_2_);
  }
  else
  {
    publishGoal(high_point_3_);
  }
}

void RefereeSystemNode::baseCruise()//基地巡航
{
  int choice = ( (420 - second_ ) / 5)%4;//五秒一点

  if(choice == 1)//基地点1
  {
    publishGoal(home_point_1_);//之后去参数服务器加点
  }
  else if(choice == 2)//基地点2
  {
    publishGoal(home_point_2_);
  }
  else if(choice == 3)//基地点3
  {
    publishGoal(home_point_3_);
  }
  else//基地点4
  {
    publishGoal(home_point_4_);
  }
}

void RefereeSystemNode::go_to_high()//上高地
{

  switch(stage_)
  {
    case Stage::IDLE:
    {
      publishGoal(pre_point_);
      stage_ = Stage::GO_PRE_POINT;
      if_turn_ = true;
      break;
    }

    case Stage::GO_PRE_POINT:
    {
      if(
        getDistance(robot_pos_, pre_point_) <
        arrive_tolerance_)
      {
        publishGoal(z1_);
        stage_ = Stage::GO_Z1;
      }
      break;
    }

    case Stage::GO_Z1:
    {
      if(
        getDistance(robot_pos_, z1_) <
        arrive_tolerance_)
      {
        publishGoal(z2_);
        stage_ = Stage::GO_Z2;
      }
      break;
    }

    case Stage::GO_Z2:
    {
      if(
        getDistance(robot_pos_, z2_) <
        arrive_tolerance_)
      {
        publishGoal(back_point_);
        stage_ = Stage::GO_BACK_POINT;
      }
      break;
    }

    case Stage::GO_BACK_POINT:
    {
      if(
        getDistance(robot_pos_, back_point_) <
        arrive_tolerance_)
      {
        stage_ = Stage::FINISHED;
      }
      break;
    }

    case Stage::FINISHED:
    {
      stage_ = Stage::IDLE;
      decision_mode_ =DecisionMode::HIGH_MODE;
      if_turn_ = false;
      break;
    }

    default:
      break;
  }
}

void RefereeSystemNode::go_to_base()//返回基地
{

  switch(stage_)
  {
    case Stage::IDLE:
    {
      publishGoal(back_point_);
      stage_ = Stage::GO_BACK_POINT;
      if_turn_ = true;
      break;
    }

    case Stage::GO_BACK_POINT:
    {
      if(
        getDistance(robot_pos_, back_point_) <
        arrive_tolerance_)
      {
        publishGoal(z2_);
        stage_ = Stage::GO_Z2;
      }
      break;
    }

    case Stage::GO_Z2:
    {
      if(
        getDistance(robot_pos_, z2_) <
        arrive_tolerance_)
      {
        publishGoal(z1_);
        stage_ = Stage::GO_Z1;
      }
      break;
    }

    case Stage::GO_Z1:
    {
      if(
        getDistance(robot_pos_, z1_) <
        arrive_tolerance_)
      {
        publishGoal(pre_point_);
        stage_ = Stage::GO_PRE_POINT;
      }
      break;
    }

    case Stage::GO_PRE_POINT:
    {
      if(
        getDistance(robot_pos_, pre_point_) <
        arrive_tolerance_)
      {
        stage_ = Stage::FINISHED;
      }
      break;
    }
    case Stage::FINISHED:
    {
      stage_ = Stage::IDLE;
      if_turn_ = false;
      decision_mode_ =DecisionMode::BASE_MODE;
      break;
    }

    default:
      break;
  }
}



