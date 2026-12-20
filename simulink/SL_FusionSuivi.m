classdef SL_FusionSuivi < matlab.System
    % Fusion et suivi : chaîne complète de perception sur un scénario, pour le plateau du modèle.
    % Localisation de la charge (EKF insfilterMARG, IMU + GNSS) -> détections des capteurs du
    % plateau -> classe par caméra -> regroupement -> pisteur multi-objets -> identité -> risque
    % de collision -> métriques (exigences Novalta). Les algorithmes se choisissent dans ce bloc.
    % Entrée : bloc « Plateau capteurs ». Sortie : [menaces identifiées à >= 40 m, menaces,
    % préavis minimal (s), fausses alertes]. Résultat complet dans la variable R_fusion.
    % Calcul : sl_fusion_suivi (même code que run_perception_scenario).

    properties (Nontunable)
        % Scénario
        Scenario = 'SU : forêt + ligne HT + chantier (Novalta 16/12)'
        % Durée simulée (s), 0 = durée du scénario
        Duree = 0
        % Localisation de la charge
        Navigation = 'Estimée : EKF insfilterMARG (IMU + magnétomètre + GNSS)'
        % Association des détections aux pistes
        Association = 'GNN : plus proche voisin global (trackerGNN)'
        % Filtre de chaque piste
        Filtre = 'EKF vitesse constante (initcvekf)'
        % Architecture de fusion
        Architecture = 'Centralisée : 1 pisteur pour tous les capteurs'
        % Classe des objets dans le pisteur
        FusionClasse = 'Dans le pisteur : fusion de classe Bayes (toolbox)'
        % Étiquette d'une caméra sans distance (mono)
        Camera = 'Guidée par le LiDAR : objet mesuré sur le rayon de visée'
        % Identité d'une piste
        Identite = 'Probabilités de classe du pisteur'
        % Seuil d'association (distance normalisée)
        SeuilAssociation = 50
        % Confirmation : M détections sur N pas
        Confirmation = [3 5]
        % Suppression : P absences sur Q pas (20 Hz)
        Suppression = [20 25]
        % Rayon de regroupement des détections (m)
        RayonRegroupement = 2.5
        % Graine du bruit des capteurs
        Graine = 7
        % Afficher les figures (pistes, alertes)
        Figures (1,1) logical = true
        % Nom des résultats (variable R_fusion, figures)
        NomFichier = 'architecture'
    end

    properties (Constant, Hidden)
        ScenarioSet = matlab.system.StringSet({'SU : forêt + ligne HT + chantier (Novalta 16/12)', ...
            'S2 : ligne HT en forêt', 'S3 : drone intrus (montagne)', 'S3b : oiseaux (mer)'})
        NavigationSet = matlab.system.StringSet({'Estimée : EKF insfilterMARG (IMU + magnétomètre + GNSS)', ...
            'Vraie (pose exacte, pour comparer)'})
        AssociationSet = matlab.system.StringSet({'GNN : plus proche voisin global (trackerGNN)', ...
            'JPDA : association probabiliste conjointe (trackerJPDA)'})
        FiltreSet = matlab.system.StringSet({'EKF vitesse constante (initcvekf)', ...
            'IMM : vitesse constante / accélération / virage (initekfimm)'})
        ArchitectureSet = matlab.system.StringSet({'Centralisée : 1 pisteur pour tous les capteurs', ...
            'Décentralisée : 1 pisteur par capteur + fusion de pistes (trackFuser)'})
        FusionClasseSet = matlab.system.StringSet({'Dans le pisteur : fusion de classe Bayes (toolbox)', ...
            'Aucune'})
        CameraSet = matlab.system.StringSet({'Guidée par le LiDAR : objet mesuré sur le rayon de visée', ...
            'Groupe 3D (distance caméra estimée à ±15 %)'})
        IdentiteSet = matlab.system.StringSet({'Probabilités de classe du pisteur', ...
            'A posteriori : cumul sur la piste (version du 09/12)'})
    end

    properties (Access = private)
        Y = nan(1, 4)
        Fait = false
    end

    methods
        function obj = SL_FusionSuivi(varargin)
            % SL_FusionSuivi('Association', '...', 'Duree', 10, ...) : utilisable hors Simulink
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function y = stepImpl(obj, D)
            if ~obj.Fait
                obj.Fait = true;
                [R, obj.Y] = sl_fusion_suivi(sl_architecture(D), obj.options());
                assignin('base', 'R_fusion', R);
                fprintf(['Fusion et suivi (%s) : %d / %d menaces identifiées à >= 40 m, préavis minimal ' ...
                    '%.1f s, %d fausses alertes. Résultat complet : variable R_fusion.\n'], ...
                    strrep(char(obj.NomFichier), '''', ''), obj.Y(1), obj.Y(2), obj.Y(3), obj.Y(4));
            end
            y = obj.Y;
        end

        function o = options(obj)
            o.scenario = strtok(obj.Scenario, ' ');
            o.duree = obj.Duree;
            o.nav = ternaire(startsWith(obj.Navigation, 'Estimée'), 'estimee', 'vraie');
            o.assoc = ternaire(startsWith(obj.Association, 'GNN'), 'gnn', 'jpda');
            o.filtre = ternaire(startsWith(obj.Filtre, 'IMM'), 'imm', 'cv');
            o.mode = ternaire(startsWith(obj.Architecture, 'Centralisée'), 'central', 'decentral');
            o.classe = ternaire(startsWith(obj.FusionClasse, 'Dans'), 'toolbox', 'aucune');
            o.camera = ternaire(startsWith(obj.Camera, 'Guidée'), 'guidee', 'groupe');
            o.identite = ternaire(startsWith(obj.Identite, 'Probabilités'), 'pisteur', 'a_posteriori');
            o.gate = obj.SeuilAssociation;
            o.confirm = obj.Confirmation;
            o.delete = obj.Suppression;
            o.eps = obj.RayonRegroupement;
            o.seed = obj.Graine;
            o.figures = obj.Figures;
        end

        function resetImpl(obj)
            obj.Fait = false;
        end

        function n = getNumInputsImpl(~)
            n = 1;
        end

        function n = getNumOutputsImpl(~)
            n = 1;
        end

        function sz = getOutputSizeImpl(~)
            sz = [1 4];
        end

        function dt = getOutputDataTypeImpl(~)
            dt = 'double';
        end

        function c = isOutputComplexImpl(~)
            c = false;
        end

        function f = isOutputFixedSizeImpl(~)
            f = true;
        end

        function n = getInputNamesImpl(~)
            n = 'plateau';
        end

        function n = getOutputNamesImpl(~)
            n = 'id40 / menaces / préavis / FA';
        end

        function icone = getIconImpl(obj)
            icone = {'Fusion et suivi', sprintf('%s · %s · %s', strtok(obj.Scenario, ' '), ...
                strtok(obj.Association, ' '), ternaire(startsWith(obj.Filtre, 'IMM'), 'IMM', 'CV'))};
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header('SL_FusionSuivi', 'Title', 'Fusion et suivi', ...
                'Text', ['Chaîne complète sur un scénario : localisation de la charge (EKF), détections ' ...
                'des capteurs du plateau, classe par caméra, regroupement, pisteur, identité, risque ' ...
                'de collision. Choisir les algorithmes ci-dessous, temps final 0, puis Run. Sortie : ' ...
                '[identifiées à 40 m, menaces, préavis minimal (s), fausses alertes] ; résultat ' ...
                'complet dans la variable R_fusion. Détail : docs\algorithmes.md, docs\identification.md.']);
        end

        function groups = getPropertyGroupsImpl
            g1 = matlab.system.display.Section('Title', 'Scénario', ...
                'PropertyList', {'Scenario', 'Duree', 'Graine'});
            g2 = matlab.system.display.Section('Title', 'Algorithmes de fusion et de suivi', ...
                'PropertyList', {'Navigation', 'Association', 'Filtre', 'Architecture', ...
                'FusionClasse', 'Camera', 'Identite'});
            g3 = matlab.system.display.Section('Title', 'Réglages du pisteur', ...
                'PropertyList', {'SeuilAssociation', 'Confirmation', 'Suppression', 'RayonRegroupement'});
            g4 = matlab.system.display.Section('Title', 'Sorties', ...
                'PropertyList', {'Figures', 'NomFichier'});
            groups = [g1, g2, g3, g4];
        end

        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';
        end

        function flag = showSimulateUsingImpl
            flag = false;
        end
    end
end

function s = ternaire(c, a, b)
if c, s = a; else, s = b; end
end
