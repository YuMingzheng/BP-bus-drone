import Problem.*;
import Parameters.*;
import IO.IO;

import javax.script.ScriptException;
import java.io.File;
import java.io.IOException;
import java.util.List;


public class Test {
    public static void main(String[] args) throws ScriptException, IOException {
//        String instanceName = "90_3_9_3_76142";
//        // String path = "D:\\硕士毕设\\bus+drone\\bus-drone-code\\data\\branch_and_price_test_instance\\" + instanceName + ".json";
//        String path = "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances\\" + instanceName + ".json";
//
//        ExtendGraph extendGraph = new ExtendGraph(path , -1 , "lgb");
//
//        int[] routes_list = new int[]{0, 5, 144, 161, 170, 14, 3, 333, 342, 350, 12, 8, 225, 233, 241, 17, 7, 320, 335, 344, 58, 67, 16, 206, 219, 6, 346, 354, 362, 15, 366};
//
//        Route route =  new Route();
//        double distance = 0;
//        for (int i = 0; i < routes_list.length - 1; i++) {
//            distance += extendGraph.distanceMatExtend[routes_list[i]][routes_list[i + 1]];
//            route.addCity(routes_list[i]);
//        }
//        route.addCity(routes_list[routes_list.length - 1]);
//        route.setDistance(distance);
//        System.out.println(route);


        List<File> files = IO.getFilesInDirectory("D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances");

        System.out.println(files.size());
    }
}
