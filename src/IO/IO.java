package IO;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Comparator;

/**
 * @author Yu Mingzheng
 * @date 2024/12/22 17:00
 * @description
 */
public class IO {
    // 将结果写入指定文件（支持追加或者新建文件）
    public static void writeToFile(Object data, String filePath, boolean append) {
        try {
            createFileIfNotExists(filePath);

            try (BufferedWriter writer = new BufferedWriter(new FileWriter(filePath, append))) {
                if (data instanceof int[]) {
                    int[] array = (int[]) data;
                    for (int i = 0; i < array.length; i++) {
                        writer.write(array[i] + (i < array.length - 1 ? ", " : ""));
                    }
                } else if (data instanceof int[][]) {
                    int[][] array2D = (int[][]) data;
                    for (int[] ints : array2D) {
                        for (int j = 0; j < ints.length; j++) {
                            writer.write(ints[j] + (j < ints.length - 1 ? ", " : ""));
                        }
                        writer.newLine();
                    }
                }else if (data instanceof String[]) {
                    String[] array = (String[]) data;
                    for (int i = 0; i < array.length; i++) {
                        writer.write(array[i] + (i < array.length - 1 ? ", " : ""));
                    }
                } else if (data instanceof ArrayList) {
                    if(((ArrayList<?>) data).get(0) instanceof Integer){
                        ArrayList<?> list = (ArrayList<?>) data;
                        for (Object item : list) {
                            writer.write(item.toString() + ", ");
                        }
                    }else if(((ArrayList<?>) data).get(0) instanceof ArrayList){
                        ArrayList<?> list = (ArrayList<?>) data;
                        for (Object item : list) {
                            ArrayList<?> list2 = (ArrayList<?>) item;
                            for(Object iterm2 : list2){
                                writer.write(iterm2.toString() + ", ");
                            }
                            writer.newLine();  // 写入换行符
                        }
                    }
                }
                else {
                    writer.write(data.toString());
                }
                writer.newLine();  // 写入换行符
            }
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    // 确保文件的路径存在，如果路径不存在则创建
    private static void createFileIfNotExists(String filePath) throws IOException {
        File file = new File(filePath);
        File parentDir = file.getParentFile();

        if (parentDir != null && !parentDir.exists()) {
            parentDir.mkdirs();  // 创建目录
        }

        if (!file.exists()) {
            file.createNewFile();  // 创建文件
        }
    }


    public static List<File> getFilesInDirectory(String directoryPath) {
        File directory = new File(directoryPath);
        List<File> fileList = new ArrayList<>();

        if (directory.exists() && directory.isDirectory()) {
            File[] files = directory.listFiles();
            if (files != null) {
                for (File file : files) {
                    if (file.isFile()) {
                        fileList.add(file);  // 只加入文件，不包括目录
                    }
                }
            }
        } else {
            System.out.println("路径无效或不是目录");
        }
        fileList.sort(Comparator.comparing(
                // 提取排序的核心键：文件名去除扩展名后分割的Long数组
                file -> {
                    // 获取纯文件名（排除路径，如"D:/files/50_1_2.json" -> "50_1_2.json"）
                    String fileName = file.getName();
                    // 去除.json扩展名（最后一个点后为扩展名，兼容文件名含点的情况）
                    String nameWithoutExt = fileName.substring(0, fileName.lastIndexOf("."));
                    // 下划线分割为数字字符串，再转为Long数组（数值排序核心）
                    String[] numStrArray = nameWithoutExt.split("_");
                    Long[] numArray = new Long[numStrArray.length];
                    for (int i = 0; i < numStrArray.length; i++) {
                        numArray[i] = Long.parseLong(numStrArray[i].trim());
                    }
                    return numArray;
                },
                // 自定义比较器：按Long数组从左到右依次数值比较
                (arr1, arr2) -> {
                    int minLen = Math.min(arr1.length, arr2.length);
                    for (int i = 0; i < minLen; i++) {
                        int compare = arr1[i].compareTo(arr2[i]);
                        if (compare != 0) {
                            return compare; // 某一字段不等，直接返回结果
                        }
                    }
                    // 前缀字段全相等，短数组排前面（如50_1 排在 50_1_2 前面）
                    return Integer.compare(arr1.length, arr2.length);
                }
        ));

        return fileList;
    }

    public static void main(String[] args) {
        List<File> files = IO.getFilesInDirectory("D:\\硕士毕设\\bus+drone\\bus-drone-code\\data\\threshold_instance");
        int i = 0 ;
    }

}