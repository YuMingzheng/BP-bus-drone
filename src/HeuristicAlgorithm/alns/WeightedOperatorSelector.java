package HeuristicAlgorithm.alns;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * 轮盘赌选择器：按权重随机选择算子，并维护自适应更新所需的统计量。
 */
public class WeightedOperatorSelector<T> {
    public static class Entry<T> {
        public final T op;
        public final String name;
        public double weight;
        public int used;
        public double scoreSum;

        public Entry(T op, String name, double weight) {
            this.op = op;
            this.name = name;
            this.weight = weight;
        }
    }

    private final List<Entry<T>> entries = new ArrayList<>();

    public void add(T op, String name, double initialWeight) {
        entries.add(new Entry<>(op, name, initialWeight));
    }

    public List<Entry<T>> entries() {
        return entries;
    }

    public Entry<T> select(Random random) {
        double sum = 0.0;
        for (Entry<T> e : entries) {
            sum += Math.max(1e-9, e.weight);
        }
        double r = random.nextDouble() * sum;
        double acc = 0.0;
        for (Entry<T> e : entries) {
            acc += Math.max(1e-9, e.weight);
            if (acc >= r) {
                return e;
            }
        }
        return entries.get(entries.size() - 1);
    }

    public void addScore(Entry<T> entry, double score) {
        entry.used++;
        entry.scoreSum += score;
    }

    public void updateWeights(double reaction) {
        for (Entry<T> e : entries) {
            if (e.used <= 0) {
                continue;
            }
            double avgScore = e.scoreSum / e.used;
            e.weight = (1.0 - reaction) * e.weight + reaction * avgScore;
            e.used = 0;
            e.scoreSum = 0.0;
        }
    }
}

