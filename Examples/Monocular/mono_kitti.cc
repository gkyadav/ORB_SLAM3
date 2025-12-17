/**
* This file is part of ORB-SLAM3
*/

#include <iostream>
#include <algorithm>
#include <fstream>
#include <chrono>
#include <iomanip>
#include <unistd.h>

#include <opencv2/core/core.hpp>
#include <System.h>

using namespace std;

void LoadImages(
    const string &strSequence,
    vector<string> &vstrImageFilenames,
    vector<double> &vTimestamps
);

int main(int argc, char **argv)
{
    if(argc != 4)
    {
        cerr << "Usage: ./mono_kitti path_to_vocabulary path_to_settings path_to_sequence" << endl;
        return 1;
    }

    vector<string> vstrImageFilenames;
    vector<double> vTimestamps;
    LoadImages(argv[3], vstrImageFilenames, vTimestamps);

    int nImages = vstrImageFilenames.size();

    ORB_SLAM3::System SLAM(
        argv[1],
        argv[2],
        ORB_SLAM3::System::MONOCULAR,
        true
    );

    float imageScale = SLAM.GetImageScale();

    vector<float> vTimesTrack(nImages);

    cout << "-------" << endl;
    cout << "Start processing sequence" << endl;
    cout << "Images: " << nImages << endl;

    cv::Mat im;

    for(int ni = 0; ni < nImages; ni++)
    {
        im = cv::imread(vstrImageFilenames[ni], cv::IMREAD_UNCHANGED);
        double tframe = vTimestamps[ni];

        if(im.empty())
        {
            cerr << "Failed to load image: " << vstrImageFilenames[ni] << endl;
            return 1;
        }

        if(imageScale != 1.f)
        {
            cv::resize(
                im, im,
                cv::Size(im.cols * imageScale, im.rows * imageScale)
            );
        }

        auto t1 = chrono::steady_clock::now();

        SLAM.TrackMonocular(
            im,
            tframe,
            vector<ORB_SLAM3::IMU::Point>(),
            vstrImageFilenames[ni]
        );

        auto t2 = chrono::steady_clock::now();

        double ttrack =
            chrono::duration_cast<chrono::duration<double>>(t2 - t1).count();

        vTimesTrack[ni] = ttrack;

        double T = 0;
        if(ni < nImages - 1)
            T = vTimestamps[ni + 1] - tframe;
        else if(ni > 0)
            T = tframe - vTimestamps[ni - 1];

        if(ttrack < T)
            usleep((T - ttrack) * 1e6);
    }

    SLAM.Shutdown();

    sort(vTimesTrack.begin(), vTimesTrack.end());

    float totalTime = 0;
    for(float t : vTimesTrack)
        totalTime += t;

    cout << "-------" << endl;
    cout << "Median tracking time: " << vTimesTrack[nImages / 2] << endl;
    cout << "Mean tracking time: " << totalTime / nImages << endl;

    SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");

    return 0;
}

void LoadImages(
    const string &strPathToSequence,
    vector<string> &vstrImageFilenames,
    vector<double> &vTimestamps)
{
    ifstream fTimes(strPathToSequence + "/times.txt");

    string line;
    while(getline(fTimes, line))
    {
        if(line.empty()) continue;
        stringstream ss(line);
        double t;
        ss >> t;
        vTimestamps.push_back(t);
    }

    string strPrefixLeft = strPathToSequence + "/image_0/";
    int nTimes = vTimestamps.size();

    vstrImageFilenames.resize(nTimes);

    for(int i = 0; i < nTimes; i++)
    {
        stringstream ss;
        ss << setfill('0') << setw(6) << i;
        vstrImageFilenames[i] = strPrefixLeft + ss.str() + ".png";
    }
}
