pragma Singleton
import QtQuick

QtObject {
    // 柔雾护眼浅灰表面与边框令牌
    readonly property color sidebar: "#E6E9EE"
    readonly property color background: "#EFF1F4"
    readonly property color navigation: "#E6E9EE"
    readonly property color surface: "#F7F8FA"
    readonly property color raised: "#EAECEF"
    readonly property color plotArea: "#F4F6F8"
    readonly property color border: "#D5DBE3"
    readonly property color borderHover: "#BDC5D1"
    readonly property color surfaceHover: "#ECEFF3"
    readonly property color grid: "#D5DBE3"

    // 高对比度文字层级
    readonly property color text: "#111622"
    readonly property color secondary: "#2D3748"
    readonly property color muted: "#5A6577"

    // 主操作与分段选中
    readonly property color accent: "#1D4ED8"
    readonly property color accentHover: "#1E40AF"
    readonly property color accentSoft: "#EFF6FF"
    readonly property color segmentActive: "#18181B"

    // 语义色
    readonly property color success: "#059669"
    readonly property color successSoft: "#ECFDF5"
    readonly property color warning: "#D97706"
    readonly property color warningSoft: "#FFFBEB"
    readonly property color error: "#DC2626"
    readonly property color errorSoft: "#FEF2F2"

    // 曲线与通道色
    readonly property color roll: "#D73651"
    readonly property color pitch: "#008875"
    readonly property color yaw: "#2164C8"
    readonly property color gx: "#D73651"
    readonly property color gy: "#008875"
    readonly property color gz: "#2164C8"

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
