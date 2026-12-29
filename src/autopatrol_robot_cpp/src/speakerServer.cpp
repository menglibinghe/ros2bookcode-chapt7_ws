#include <rclcpp/rclcpp.hpp>
#include <autopatrol_interfaces/srv/speech_text.hpp>
#include <espeak-ng/speak_lib.h>    //espeak-ng 语音合成库的 C 语言头文件
#include <string> 

//create voice speaker service: speak_text_srv,
// receive the message ,then speak out in Chhinese
using std::placeholders::_1;
using std::placeholders::_2;
using autopatrol_interfaces::srv::SpeechText;

class Speaker : public rclcpp::Node {
public:
    // 修复1：加上 std:: 命名空间，并使用常量引用传递
    Speaker(std::string node_name) : Node(node_name) {
        
        //初始化espeak-ng库。AUDIO_OUTPUT_PLAYBACK表示直接播放音频；第一个0表示使用默认缓冲区大小；nullptr表示使用默认数据路径；最后一个0为保留标志位。
        espeak_Initialize(AUDIO_OUTPUT_PLAYBACK, 0, nullptr, 0);
        
        // 设置语速 (140词/分钟) 和 音高 (80)
        espeak_SetParameter(espeakRATE, 140, 0);
        espeak_SetParameter(espeakPITCH, 80, 0);
        
        // 设置为中文语音
        espeak_SetVoiceByName("cmn");

        //SpeechText为原始的srv文件名，自动生成的C++类名为SpeechText，对应头文件为speech_text.hpp
        server_ = this->create_service<SpeechText>(
            "speak_text_srv",                           //服务名称
            std::bind(&Speaker::speak_text_callback, this, _1, _2)  //_1 和 _2 分别占位请求和响应指针
        );
        
        RCLCPP_INFO(this->get_logger(), "Speaker Service is ready.");
    }

    // 析构函数：节点销毁时释放 espeak 资源
    ~Speaker() {
        espeak_Terminate();
    }

private:
    rclcpp::Service<SpeechText>::SharedPtr server_;

    void speak_text_callback(
        const std::shared_ptr<SpeechText::Request> request,
        std::shared_ptr<SpeechText::Response> response) 
    {
        RCLCPP_INFO(this->get_logger(), "Received text to speak: %s", request->text.c_str());
        
        // 调用 espeak-ng 合成并播放语音 (假设你的srv文件中请求字段叫 text)
        // espeakCHARS_UTF8 确保正确解析中文字符
        espeak_Synth(
            request->text.c_str(),      //取请求字段的字符串
            request->text.size() + 1,   //长度加上末尾的空字符\0
            0,                          //从起始位置开始播放
            POS_CHARACTER,              //偏移量以字符为单位 
            0,                          //结束位置（0 表示直到末尾）
            espeakCHARS_UTF8,           //指定输入编码为 UTF-8，确保中文正确解析
            nullptr,                    //事件回调与用户数据指针，此处不使用，则这两处都为空指针nullptr
            nullptr
        );
        
        // 等待语音播放完毕再返回响应（根据实际需求决定是否阻塞）
        espeak_Synchronize(); 
        
        response->result = true; 
    }
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Speaker>("speaker_node");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}


