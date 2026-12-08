#include <nvwa_common/b129_recovery_order.hpp>
#include <cassert>
#include <limits>
#include <string>
using namespace nvwa;
int main(){
  const std::vector<B129RecoveryRank> ranks{{0,1.0,900},{1,2.55,180},{2,1.8,800},
    {3,2.55,220},{4,1.2,600},{5,std::numeric_limits<double>::quiet_NaN(),1000}};
  auto distance=b129RecoveryOrder(ranks,false);
  assert(distance.size()==5);
  assert(distance[0].index==3&&distance[1].index==1&&distance[2].index==2);
  auto support=b129RecoveryOrder(ranks,true);
  assert(support[0].index==0&&support[1].index==2&&support[2].index==4);
  auto eq=[](const char* a,const char* b){return std::string(a)==b;};
  assert(eq(b129RecoveryBand(2.),"FAR"));
  assert(eq(b129RecoveryBand(1.5),"MID"));
  assert(eq(b129RecoveryBand(1.499),"NEAR"));
  assert(eq(b129NearQuota(1.,1),"OK"));
  assert(eq(b129NearQuota(1.,2),"NEAR_QUOTA"));
  assert(eq(b129NearQuota(1.5,2),"OK"));
  assert(eq(b129NearQuota(2.5,2),"OK"));
}
