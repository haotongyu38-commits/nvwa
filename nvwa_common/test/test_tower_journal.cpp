#include <nvwa_common/tower_journal.hpp>
#include <cassert>
#include <filesystem>
#include <iostream>
#include <unistd.h>
int main(){
  const auto path=std::filesystem::temp_directory_path()/
    ("nvwa_journal_"+std::to_string(::getpid())+".txt");
  std::filesystem::remove(path);
  nvwa::TowerJournal journal(path);
  assert(!journal.load());
  nvwa::JournalTower r;
  r.site=3;r.version=7;r.stamp=123.5;r.confidence=.97;
  r.top="RED_UP";r.layers={"block350_blue","block350_red","top200"};
  assert(journal.record(r));assert(!journal.record(r));
  assert(journal.entries().at(3).trusted_this_session);
  nvwa::TowerJournal reboot(path);
  assert(reboot.load());
  assert(reboot.entries().at(3).version==7);
  assert(!reboot.entries().at(3).trusted_this_session);
  r.version=6;assert(!reboot.record(r));
  r.version=8;r.top="UNKNOWN";assert(!reboot.record(r));
  r.top="BLUE_UP";assert(reboot.record(r));
  {std::ofstream corrupt(path,std::ios::trunc);corrupt<<"invalid\n";}
  nvwa::TowerJournal damaged(path);assert(!damaged.load());
  assert(damaged.entries().empty());
  std::filesystem::remove(path);
  std::cout<<"Tower journal tests passed\n";
}
