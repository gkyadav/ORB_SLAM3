#include <iostream>
#include <algorithm>
#include <fstream>
#include <chrono>
#include <unistd.h>

#include <opencv2/core/core.hpp>
#include <System.h>

using namespace std;

void LoadImages(
    const string &strImagePath,
    const string &strPathTimes,
    vector<string> &vstrImages,
    vector<double> &vTimeStamps
);

int main(int argc, char **argv)
{
    if(argc < 5)
    {
        cerr << "Usage: ./mono_euroc vocab settings seq times" << endl;
        return 1;
    }

    const int num_seq = (argc - 3) / 2;

    vector<vector<string>> vstrImageFilenames(num_seq);
    vector<vector<double>> vTimestampsCam(num_seq);
    vector<int> nImages(num_seq);

    for (int seq = 0; seq < num_seq; seq++)
    {
        LoadImages(
            string(argv[2 * seq + 3]) + "/mav0/cam0/data",
            string(argv[2 * seq + 4]),
            vstrImageFilenames[seq],
            vTimestampsCam[seq]
        );
        nImages[seq] = vstrImageFilenames[seq].size();
    }

    ORB_SLAM3::System SLAM(
        argv[1], argv[2],
        ORB_SLAM3::System::MONOCULAR,
        false
    );

    float imageScale = SLAM.GetImageScale();

    for (int seq = 0; seq < num_seq; seq++)
    {
        for (size_t ni = 0; ni < vstrImageFilenames[seq].size(); ni++)
        {
            cv::Mat im = cv::imread(
                vstrImageFilenames[seq][ni],
                cv::IMREAD_UNCHANGED
            );

            double tframe = vTimestampsCam[seq][ni];
            if (im.empty()) return 1;

            if (imageScale != 1.f)
            {
                cv::resize(
                    im, im,
                    cv::Size(im.cols * imageScale, im.rows * imageScale)
                );
            }

            auto t1 = chrono::steady_clock::now();
            SLAM.TrackMonocular(im, tframe);
            auto t2 = chrono::steady_clock::now();

            double ttrack =
                chrono::duration_cast<chrono::duration<double>>(t2 - t1).count();

            if (ni + 1 < vTimestampsCam[seq].size())
            {
                double T = vTimestampsCam[seq][ni + 1] - tframe;
                if (ttrack < T)
                    usleep((T - ttrack) * 1e6);
            }
        }

        if (seq + 1 < num_seq)
            SLAM.ChangeDataset();
    }

    SLAM.Shutdown();
    SLAM.SaveTrajectoryEuRoC("CameraTrajectory.txt");
    SLAM.SaveKeyFrameTrajectoryEuRoC("KeyFrameTrajectory.txt");

    return 0;
}

void LoadImages(
    const string &strImagePath,
    const string &strPathTimes,
    vector<string> &vstrImages,
    vector<double> &vTimeStamps)
{
    ifstream fTimes(strPathTimes);
    string s;
    while (getline(fTimes, s))
    {
        if (!s.empty())
        {
            stringstream ss(s);
            double t;
            ss >> t;
            vstrImages.push_back(strImagePath + "/" + ss.str() + ".png");
            vTimeStamps.push_back(t * 1e-9);
        }
    }
}
