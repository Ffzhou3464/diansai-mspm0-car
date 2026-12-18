pragma Singleton
import QtQuick

QtObject {
    property bool darkMode: true

    // 双主题表面与边框令牌（默认护眼深石墨，浅色保留柔雾浅灰）
    readonly property color sidebar: darkMode ? "#16191E" : "#E6E9EE"
    readonly property color background: darkMode ? "#1B1F26" : "#EFF1F4"
    readonly property color navigation: darkMode ? "#16191E" : "#E6E9EE"
    readonly property color surface: darkMode ? "#222731" : "#F7F8FA"
    readonly property color raised: darkMode ? "#2A303C" : "#EAECEF"
    readonly property color plotArea: darkMode ? "#181C22" : "#F4F6F8"
    readonly property color border: darkMode ? "#313846" : "#D5DBE3"
    readonly property color borderHover: darkMode ? "#475266" : "#BDC5D1"
    readonly property color surfaceHover: darkMode ? "#303846" : "#ECEFF3"
    readonly property color grid: darkMode ? "#313846" : "#D5DBE3"

    // 高对比度文字层级
    readonly property color text: darkMode ? "#E8ECF2" : "#111622"
    readonly property color secondary: darkMode ? "#B0BAC9" : "#2D3748"
    readonly property color muted: darkMode ? "#828FA3" : "#5A6577"

    // 主操作与分段选中
    readonly property color accent: darkMode ? "#3B82F6" : "#1D4ED8"
    readonly property color accentHover: darkMode ? "#2563EB" : "#1E40AF"
    readonly property color accentSoft: darkMode ? "#1E2E4A" : "#EFF6FF"
    readonly property color segmentActive: darkMode ? "#3B82F6" : "#18181B"

    // 语义色
    readonly property color success: darkMode ? "#34D399" : "#059669"
    readonly property color successSoft: darkMode ? "#142D27" : "#ECFDF5"
    readonly property color warning: darkMode ? "#FBBF24" : "#D97706"
    readonly property color warningSoft: darkMode ? "#332915" : "#FFFBEB"
    readonly property color error: darkMode ? "#F87171" : "#DC2626"
    readonly property color errorSoft: darkMode ? "#351C21" : "#FEF2F2"

    // 曲线与通道色
    readonly property color roll: darkMode ? "#FB7185" : "#D73651"
    readonly property color pitch: darkMode ? "#2DD4BF" : "#008875"
    readonly property color yaw: darkMode ? "#60A5FA" : "#2164C8"
    readonly property color gx: darkMode ? "#FB7185" : "#D73651"
    readonly property color gy: darkMode ? "#2DD4BF" : "#008875"
    readonly property color gz: darkMode ? "#60A5FA" : "#2164C8"

    // 字体与字号令牌
    readonly property string fontBody: "Microsoft YaHei UI"
    readonly property string fontMono: "Cascadia Mono"
    readonly property int fontTitle: 16
    readonly property int fontSection: 14
    readonly property int fontText: 13
    readonly property int fontCaption: 12
    readonly property int fontKpi: 21

    // 尺寸、圆角与间距令牌
    readonly property int controlHeight: 30
    readonly property int radiusSmall: 6
    readonly property int radiusCard: 10
    readonly property int spaceSm: 8
    readonly property int spaceMd: 12
    readonly property int space: 16
    readonly property int pagePadding: 16
}
