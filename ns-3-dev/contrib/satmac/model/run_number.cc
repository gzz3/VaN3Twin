#include "run_number.h"

namespace ns3 {

RunNumber&
RunNumber::GetInstance()
{
    static RunNumber instance;
    return instance;
}

RunNumber::RunNumber()
    : m_run_num(0),
      m_slotgroup_ena(false),
      m_adj_ena_sg(false),
      m_adjRatio_low_sg(0.4),
      m_adjRatio_high_sg(0.8),
      m_variable_packet_size_ena(false)
{
}

}  // namespace ns3
