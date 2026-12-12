// D 환경 진단 전용 DDS 구독기. 발행자·차량 제어·센서 설정 변경이 없다.
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/SampleInfo.hpp>
#include <fastdds/dds/topic/Topic.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>
#include <fastdds/dds/core/status/SubscriptionMatchedStatus.hpp>
#include <fastdds/rtps/common/SerializedPayload.h>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>
#include <vector>
#include <stdexcept>

namespace diagnostic_dds=eprosima::fastdds::dds;
namespace rtps=eprosima::fastrtps::rtps;
using Return=eprosima::fastrtps::types::ReturnCode_t;
struct Original {std::vector<unsigned char> bytes;};
class OriginalImuType final:public diagnostic_dds::TopicDataType {
public:
 OriginalImuType(){setName("sensor_msgs::msg::dds_::Imu_");m_typeSize=4096;m_isGetKeyDefined=false;auto_fill_type_object(false);auto_fill_type_information(false);}
 bool serialize(void*,rtps::SerializedPayload_t*)override{return false;}
 bool deserialize(rtps::SerializedPayload_t* p,void* out)override{
  if(p->length<24||p->length>4096)return false;
  auto& b=static_cast<Original*>(out)->bytes;b.assign(p->data,p->data+p->length);return true;
 }
 std::function<uint32_t()>getSerializedSizeProvider(void*)override{return [](){return 4096u;};}
 void*createData()override{return new Original;}
 void deleteData(void* p)override{delete static_cast<Original*>(p);}
 bool getKey(void*,rtps::InstanceHandle_t*,bool=false)override{return false;}
};
static int64_t now_ns(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();}
static uint32_t u32(const unsigned char* p,bool little){uint32_t x=0;for(int i=0;i<4;++i)x|=uint32_t(p[i])<<(8*(little?i:3-i));return x;}
int main(int argc,char**argv){
 try{
  if(argc!=4)throw std::runtime_error("인자: 관측초 출력JSONL DDS프로필XML");
  const double seconds=std::stod(argv[1]);if(seconds<1||seconds>1800)throw std::runtime_error("관측 시간 범위 오류");
  std::ifstream existing(argv[2]);if(existing.good())throw std::runtime_error("기존 결과 덮어쓰기 금지");
  auto*factory=diagnostic_dds::DomainParticipantFactory::get_instance();
  if(factory->load_XML_profiles_file(argv[3])!=Return::RETCODE_OK)throw std::runtime_error("DDS 프로필 읽기 실패");
  diagnostic_dds::DomainParticipantQos pq;factory->get_default_participant_qos(pq);pq.name("edgenode_d95_imu_sequence_readonly");
  auto*participant=factory->create_participant(0,pq);if(!participant)throw std::runtime_error("진단 DDS participant 생성 실패");
  diagnostic_dds::TypeSupport type(new OriginalImuType);type.register_type(participant);
  auto*topic=participant->create_topic("rt/Imu",type.get_type_name(),diagnostic_dds::TOPIC_QOS_DEFAULT);
  auto*subscriber=participant->create_subscriber(diagnostic_dds::SUBSCRIBER_QOS_DEFAULT);
  diagnostic_dds::DataReaderQos rq;subscriber->get_default_datareader_qos(rq);rq.reliability().kind=diagnostic_dds::BEST_EFFORT_RELIABILITY_QOS;rq.durability().kind=diagnostic_dds::VOLATILE_DURABILITY_QOS;
  rq.history().kind=diagnostic_dds::KEEP_LAST_HISTORY_QOS;rq.history().depth=4096;
  rq.resource_limits().max_samples=8192;rq.resource_limits().max_samples_per_instance=8192;rq.resource_limits().allocated_samples=64;
  auto*reader=subscriber->create_datareader(topic,rq);if(!reader)throw std::runtime_error("IMU 진단 reader 생성 실패");
  std::ofstream output(argv[2]);Original original;diagnostic_dds::SampleInfo info;uint64_t samples=0,invalid=0;int max_matches=0;
  auto started=std::chrono::steady_clock::now();
  while(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()<seconds){
   diagnostic_dds::SubscriptionMatchedStatus matched;reader->get_subscription_matched_status(matched);max_matches=std::max(max_matches,matched.current_count);
   if(reader->take_next_sample(&original,&info)!=Return::RETCODE_OK){std::this_thread::sleep_for(std::chrono::milliseconds(1));continue;}
   if(!info.valid_data)continue;
   const auto&b=original.bytes;bool little=(b[1]&1)!=0;uint32_t sec=u32(b.data()+4,little),nano=u32(b.data()+8,little),length=u32(b.data()+12,little);
   if(nano>=1000000000||length!=6||b.size()<16+length||std::memcmp(b.data()+16,"IMU-3\0",6)!=0){++invalid;continue;}
   std::ostringstream guid,hex;guid<<info.sample_identity.writer_guid();hex<<std::hex<<std::setfill('0');for(auto x:b)hex<<std::setw(2)<<unsigned(x);
   output<<"{\"source_ns\":"<<(int64_t(sec)*1000000000+nano)<<",\"callback_ns\":"<<now_ns()<<",\"dds_source_ns\":"<<info.source_timestamp.to_ns()<<",\"dds_received_ns\":"<<info.reception_timestamp.to_ns()<<",\"writer_guid\":\""<<guid.str()<<"\",\"writer_sequence\":"<<info.sample_identity.sequence_number().to64long()<<",\"cdr_bytes\":"<<b.size()<<",\"original_cdr_hex\":\""<<hex.str()<<"\"}\n";
   if(++samples%100==0)output.flush();
  }
  output.close();participant->delete_contained_entities();factory->delete_participant(participant);
  std::cout<<"읽기 전용 IMU 표본="<<samples<<" 원본검사실패="<<invalid<<" 최대발행매칭="<<max_matches<<"\n";
  return(samples>10&&invalid==0&&max_matches>0)?0:1;
 }catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 2;}
}
